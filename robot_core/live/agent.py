"""
Gemini Live agent: continuous audio in, tool calls out.

This replaces the turn-based loop entirely. There is no push-to-listen, no
per-utterance upload, no ambient calibration, no local speech gate and no
request budget — all of that existed to decide *when* to spend a request, and
a streaming session has no discrete requests to spend.

What the model gets is a live microphone and the robot's actual functions. It
decides when the operator has finished speaking (server-side VAD) and calls
`drive`, `turn`, `stop` or `answer` directly.

Two tasks run concurrently:

    _pump_audio   microphone -> session, forever
    _pump_events  session -> tool dispatch, forever

They are cancelled together. If either dies the session is torn down, the
failure is spoken aloud (naming the cause), and the supervisor reconnects — in
that order, because the announcement must not play into a live microphone.

Audio format
------------
16 kHz signed 16-bit mono PCM upstream, which is what the Live API expects and
what the Pi's capture path already produces. Gemini's server-side VAD determines
speech activity; this client continuously streams the PCM and does not implement
its own speech gate.
"""

from __future__ import annotations

import asyncio
import logging
import re
import subprocess
import time
from typing import Any, Dict, Optional

from robot_core import settings
from robot_core import robot_log
from robot_core import speech
from robot_core import status
from robot_core import task_cancel
from robot_core import audio_route
from robot_core.live.tools import RobotTools, declarations

_tools: Optional[RobotTools] = None          # the running agent's tools, for start_task


def start_task(task: str, name: str = "") -> Dict[str, Any]:
    """Queue a task (follow, explore...) from outside the conversation, e.g. the voice node's task/follow
    service: the same queue the run_task tool uses, so it runs exactly as if asked by voice."""
    if _tools is None:
        return {"ok": False, "error": "the voice agent is not running"}
    return _tools._run_task(task, name)

logger = logging.getLogger(__name__)

SEND_SAMPLE_RATE = 16000     # uplink: what the Live API expects
RECV_SAMPLE_RATE = 24000     # downlink: what it returns (only used if played)
CHUNK_FRAMES = 640           # 40 ms at 16 kHz


class LiveAgentError(RuntimeError):
    """The Live session could not be established or has failed."""


class LiveConfigError(LiveAgentError):
    """The session was rejected for how it was configured.

    Kept separate from ordinary failures because retrying is pointless and
    actively harmful: the same config will be refused every time, and each
    attempt brakes the motors and writes another identical error. One bad
    setting should produce one clear line, not a log full of them.
    """


def _is_config_rejection(exc: BaseException) -> bool:
    text = f"{type(exc).__name__} {exc}".lower()
    return (
        "1007" in text                       # websocket policy violation
        or "not supported by the model" in text
        or "invalid_argument" in text
        or "response modalities" in text
    )


class LiveAgent:
    """One connected session. Construct, `run()`, and it returns when done."""

    def __init__(self, tools: RobotTools, model: Optional[str] = None,
                 system_prompt: Optional[str] = None, tool_declarations=declarations,
                 announce: bool = True, role: str = "main",
                 route: Optional[audio_route.Route] = None,
                 resume: bool = False, resume_handle: Optional[str] = None) -> None:
        # The defaults are the main session; the cancel listener
        # (live/cancel_watch.py) passes its own prompt and tool, and no chime.
        # With a `route` the session ends (`rerouted`) when the buds come or go.
        self.route, self.rerouted = route, False
        self.go_away = False                  # the server announced the session's end: reconnect, no brake
        # resume: session resumption + context-window compression (main session only).
        # resume_handle: the server's token for the conversation to carry on; updated as it sends new ones.
        self._resume, self.resumed_from, self.resume_handle = resume, resume_handle, resume_handle
        self.connected = False
        self.model = model or settings.GEMINI_LIVE_MODEL
        self._tools = tools
        self._prompt = system_prompt or settings.LIVE_SYSTEM_PROMPT
        self._declarations = tool_declarations
        self._announce, self.role = announce, role
        self._audio_q: "asyncio.Queue[bytes]" = asyncio.Queue(maxsize=64)
        self._stream = None
        self._dropped = 0
        self._audio_out_bytes = 0
        self._out = None
        self._dispatching = False

    # ------------------------------------------------------------------ #

    def _config(self) -> Dict[str, Any]:
        from google.genai import types  # type: ignore

        # AUDIO, because the native-audio Live models are speech-to-speech and
        # reject TEXT outright ("1007 ... response modalities (TEXT) is not
        # supported by the model").
        #
        # The robot is still silent. response_modalities controls what the
        # model GENERATES, not what we render — and nothing here plays the
        # returned PCM. It is read off the socket and dropped, so no speaker
        # ever emits it and the microphone never hears it.
        #
        # The transcriptions are what make that free: rather than losing the
        # model's words, we get them as text for logs.json, plus a transcript
        # of what it heard the operator say. On a robot with no screen, that
        # pair is the difference between "it ignored me" and "it misheard me".
        cfg: Dict[str, Any] = {
            "response_modalities": [settings.LIVE_RESPONSE_MODALITY],
            "system_instruction": self._prompt,
            "tools": [{"function_declarations": self._declarations()}],

            # Let Gemini perform server-side voice activity detection (VAD).
            #
            # We continuously stream microphone PCM with send_realtime_input().
            # Gemini decides when speech starts/ends; we do NOT send
            # activity_start/activity_end ourselves.
            #
            # TURN_INCLUDES_ONLY_ACTIVITY means the user's turn contains
            # detected activity rather than accumulating all the silence between
            # turns. This is the desired behavior for a continuously-open mic.
            "realtime_input_config": types.RealtimeInputConfig(
                automatic_activity_detection=types.AutomaticActivityDetection(
                    disabled=False,
                    silence_duration_ms=800,     # a pause after "Robin" stays in the same turn
                ),
                turn_coverage="TURN_INCLUDES_ONLY_ACTIVITY",
            ),
        }
        if hasattr(types, "Behavior"):
            # gemini-3.8-live runs tool calls in the background by default and then acts
            # again on the "queued" answers and the [robot] results: moves repeat. BLOCKING
            # is how 3.1 behaved, which the move queue and _pump_results are built for.
            for decl in cfg["tools"][0]["function_declarations"]:
                decl.behavior = types.Behavior.BLOCKING
        try:
            cfg["input_audio_transcription"] = types.AudioTranscriptionConfig()
            cfg["output_audio_transcription"] = types.AudioTranscriptionConfig()
        except AttributeError:
            # Older SDK without the config type — the agent still works, the
            # log is just quieter about what was said.
            logger.debug("SDK has no AudioTranscriptionConfig; skipping")
        if self._resume:
            # Carry the conversation across the ~10 min connection resets (GoAway), and
            # drop the oldest turns (never the system prompt) instead of ending the
            # session at its length limit.
            cfg["session_resumption"] = types.SessionResumptionConfig(handle=self.resume_handle)
            cfg["context_window_compression"] = types.ContextWindowCompressionConfig(
                sliding_window=types.SlidingWindow())
        return cfg

    # ------------------------------------------------------------------ #

    def _open_microphone(self) -> None:
        import sounddevice as sd  # type: ignore

        loop = asyncio.get_running_loop()

        def callback(indata, frames, time_info, status):  # runs on PortAudio's thread
            if status:
                logger.debug("audio input status: %s", status)
            # call_soon_threadsafe because this fires on PortAudio's own
            # thread, not the event loop.
            try:
                loop.call_soon_threadsafe(self._offer, bytes(indata))
            except RuntimeError:
                pass                     # loop closing

        self._stream = sd.RawInputStream(
            samplerate=SEND_SAMPLE_RATE,
            blocksize=CHUNK_FRAMES,
            device=settings.AUDIO_INPUT_DEVICE or None,
            dtype="int16",
            channels=1,
            callback=callback,
        )
        self._stream.start()

    def _offer(self, chunk: bytes) -> None:
        """Enqueue a chunk, dropping the oldest if we have fallen behind.

        Dropping beats blocking: if the uplink stalls, the newest audio is what
        matters and an unbounded queue would just grow until the robot was
        acting on minute-old speech.
        """
        try:
            self._audio_q.put_nowait(chunk)
        except asyncio.QueueFull:
            self._dropped += 1
            try:
                self._audio_q.get_nowait()
                self._audio_q.put_nowait(chunk)
            except (asyncio.QueueEmpty, asyncio.QueueFull):
                pass
            robot_log.event_throttled(
                "audio.error", key="uplink-lag", window_s=30.0,
                level=logging.WARNING, stage="mic-queue",
                err="uplink behind, dropping audio", dropped=self._dropped,
            )

    def _close_microphone(self) -> None:
        if self._out is not None:
            try:
                self._out.stop()
                self._out.close()
            except Exception:
                pass
            self._out = None
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None

    # ------------------------------------------------------------------ #

    async def _pump_audio(self, session) -> None:
        from google.genai import types  # type: ignore

        while True:
            chunk = await self._audio_q.get()
            blob = types.Blob(data=chunk,
                              mime_type=f"audio/pcm;rate={SEND_SAMPLE_RATE}")
            t0 = time.monotonic()
            # send_realtime_input is the current name; older SDKs used
            # send(input=..., end_of_turn=False). Try the modern one first.
            # Watchdog: a send stuck behind a dead/back-pressured socket would
            # otherwise hang here forever while the mic queue drops everything.
            # Raising lets _run_supervised reconnect.
            # Not wait_for: on timeout it waits for the stuck send to finish cancelling,
            # which on a dead connection took minutes. asyncio.wait returns on time,
            # then the socket is aborted so everything stuck on it unwinds at once.
            send = asyncio.ensure_future(
                session.send_realtime_input(audio=blob) if hasattr(session, "send_realtime_input")
                else session.send(input=blob))
            done, _ = await asyncio.wait({send}, timeout=settings.LIVE_SEND_TIMEOUT_S)
            if not done:
                send.add_done_callback(lambda t: t.cancelled() or t.exception())   # nothing left to report it
                _abort_socket(session)
                raise LiveAgentError(
                    f"uplink stuck: send took >{settings.LIVE_SEND_TIMEOUT_S}s")
            send.result()

            # A single chunk is ~64 ms of audio. If sending one takes longer
            # than that we are falling behind in real time, and the mic queue
            # is about to start dropping. Says WHY the uplink stalled, rather
            # than only that it did.
            sent_s = time.monotonic() - t0
            if sent_s > settings.LIVE_SEND_WARN_S:
                robot_log.event_throttled(
                    "audio.error", key="send-slow", window_s=30.0,
                    level=logging.WARNING, stage="uplink-send",
                    err="websocket send is slower than real time",
                    send_s=round(sent_s, 2), qdepth=self._audio_q.qsize(),
                )

    async def _pump_events(self, session) -> None:
        """Read the socket forever, across an unbounded number of turns.

        `session.receive()` is a ONE-TURN generator: google-genai breaks out of
        it the moment a message arrives with `server_content.turn_complete`.
        A bare `async for response in session.receive()` therefore does not mean
        "read until the session ends", it means "read until the model finishes
        answering once" — and then it returns, normally, with no exception and
        nothing in the log to say so.

        Nobody is reading the socket after that. The websocket's inbound queue
        fills, the library's reader task stops draining the TCP buffer, and the
        pongs that answer the server's keepalive pings are never processed. One
        ping_interval plus one ping_timeout later (20 s + 20 s in `websockets`,
        which is why the gap was always ~20-40 s and never anything else) the
        server gives up:

            1011 (internal error) keepalive ping timeout

        So: restart the generator each turn. The outer loop is the session; the
        inner loop is one turn.
        """
        last = time.monotonic()
        while True:
            turn_msgs = 0
            async for response in session.receive():
                turn_msgs += 1
                # How long this loop went without reading the socket. If it
                # grows, the receive side has stopped draining and back-pressure
                # will stall the microphone uplink next, so measure it directly
                # rather than inferring it from the wreckage.
                gap = time.monotonic() - last
                if gap > settings.LIVE_STALL_WARN_S:
                    robot_log.event_throttled(
                        "audio.error", key="recv-stall", window_s=30.0,
                        level=logging.WARNING, stage="receive-loop",
                        err="event loop did not read the socket",
                        stalled_s=round(gap, 2),
                    )
                last = time.monotonic()

                if getattr(response, "go_away", None) is not None:
                    # The server is about to end the session (its length limit). Leave
                    # now and reconnect, instead of being cut off with 1008.
                    robot_log.event("voice.goaway", time_left=str(getattr(response.go_away, "time_left", "")))
                    self.go_away = True
                    return

                upd = getattr(response, "session_resumption_update", None)
                if upd is not None and getattr(upd, "resumable", False) and getattr(upd, "new_handle", None):
                    self.resume_handle = upd.new_handle       # the latest point the conversation can resume from

                calls = self._extract_tool_calls(response)
                if calls:
                    await self._handle_tool_calls(session, calls)
                    last = time.monotonic()
                    continue

                # Audio comes back because the model is speech-to-speech, but
                # the robot is silent by design: read it off the socket and drop
                # it. Nothing plays it, so nothing re-enters the microphone.
                self._drain_audio(response)
                self._log_transcripts(response)

            # A turn that yielded nothing means the socket is gone rather than
            # that the turn was short — `_receive()` returned falsy instead of
            # raising. Without this the outer loop becomes a hot spin that
            # starves the mic uplink and never reconnects.
            if turn_msgs == 0:
                raise LiveAgentError(
                    "live session closed by the server (receive stream ended)")
            last = time.monotonic()

    async def _pump_route(self) -> None:
        """Returns when the buds come or go, which ends the session so the
        supervisor reconnects with the right mic and prompt."""
        while True:
            await asyncio.sleep(audio_route.poll_interval())
            now = await asyncio.to_thread(audio_route.current)
            if now.mode != self.route.mode:
                self.rerouted = True
                return

    async def _pump_task(self) -> None:
        """Returns once a queued task is ready to run (after any preceding queued moves
        finish and the current tool batch has sent its tool_response), ending the session
        cleanly so `_run_supervised` can run it."""
        poll = getattr(self._tools, "poll_queue", None)
        while self._tools.pending is None or self._dispatching:
            if poll is not None:
                poll()
            await asyncio.sleep(0.1)

    async def _pump_results(self, session, results) -> None:
        """Tell the model what actually happened to the moves it queued.

        Every tool answers "queued" and returns — that is what keeps the
        microphone alive. The cost is that the model has no idea how a move
        ended: it asks for 3 m, the guardian halts it at 0.4 m, and as far as
        the model knows the robot is still driving.

        Polling does not fix this. A `get_status` tool only helps if the model
        remembers to call it, and it will not. So push instead: each finished
        move becomes one short line of context, injected without ending the
        turn, and the model simply knows.

        This is the difference between an open-loop and a closed-loop agent,
        and it is the whole reason the backend carries a results queue.
        """
        on_result = getattr(self._tools, "on_motion_result", None)
        while True:
            event = await results.get()
            note = on_result(event) if on_result is not None else ""
            text = (f"[robot] {event['op']} {event['value']:g}: "
                    f"{event['status']}" + (f" ({note})" if note else ""))
            robot_log.event("voice.feedback", text=text)
            await session.send_client_content(
                turns={"role": "user", "parts": [{"text": text}]},
                turn_complete=False,
            )

    def _drain_audio(self, response) -> None:
        """Discard generated speech. Counted, so 'silent' stays a deliberate
        choice rather than something we stopped noticing."""
        data = getattr(response, "data", None)
        if not data:
            return
        self._audio_out_bytes += len(data)

        if settings.LIVE_PLAY_AUDIO:
            # Off by default, and it should stay off: the microphone is open
            # for the whole session, so anything played here is streamed
            # straight back to the model as if the operator had said it.
            self._play(data)
            return

        robot_log.event_throttled(
            "voice.say", key="discarded", window_s=300.0,
            text="(model speech discarded — robot answers by moving)",
            bytes_dropped=self._audio_out_bytes,
        )

    def _play(self, pcm: bytes) -> None:
        try:
            import numpy as np  # type: ignore
            import sounddevice as sd  # type: ignore

            if self._out is None:
                self._out = sd.OutputStream(
                    samplerate=RECV_SAMPLE_RATE, channels=1, dtype="int16")
                self._out.start()
            self._out.write(np.frombuffer(pcm, dtype="<i2"))
        except Exception as e:
            robot_log.event_throttled(
                "audio.error", key="playback", window_s=60.0,
                level=logging.WARNING, stage="live-playback",
                err=f"{type(e).__name__}: {e}")

    def _log_transcripts(self, response) -> None:
        """What the model heard, and what it would have said.

        The only window into the conversation on a robot with no screen.
        """
        server = getattr(response, "server_content", None)
        if server is None:
            return
        heard = getattr(server, "input_transcription", None)
        said = getattr(server, "output_transcription", None)

        text = getattr(heard, "text", None)
        if text and text.strip():
            robot_log.event("voice.heard", text=text.strip()[:400])
            heard_hook = getattr(self._tools, "heard", None)     # the cancel listener's phrase match
            if heard_hook is not None:
                heard_hook(text.strip())

        text = getattr(said, "text", None)
        if text and text.strip():
            robot_log.event("voice.say", text=text.strip()[:400], spoken=False)

    @staticmethod
    def _extract_tool_calls(response) -> list:
        """Tool calls have lived in two places across SDK versions.

        Checking both costs nothing and avoids a silent no-op where the robot
        hears commands, decides what to do, and never does it.
        """
        tc = getattr(response, "tool_call", None)
        if tc is None:
            server = getattr(response, "server_content", None)
            tc = getattr(server, "tool_call", None) if server else None
        return list(getattr(tc, "function_calls", []) or []) if tc else []

    async def _handle_tool_calls(self, session, calls) -> None:
        from google.genai import types  # type: ignore

        self._dispatching = True
        try:
            responses = []
            for call in calls:
                name = getattr(call, "name", "")
                args = dict(getattr(call, "args", {}) or {})
                t0 = time.monotonic()
                result = await self._tools.dispatch(name, args)
                logger.info("tool %s(%s) -> %s in %.2fs",
                            name, args, result, time.monotonic() - t0)
                responses.append(types.FunctionResponse(
                    id=getattr(call, "id", None), name=name,
                    response={"output": result},
                ))

            if hasattr(session, "send_tool_response"):
                await session.send_tool_response(function_responses=responses)
            else:
                await session.send(input={"tool_response": {
                    "function_responses": [
                        {"id": r.id, "name": r.name, "response": r.response}
                        for r in responses
                    ]
                }})
        finally:
            self._dispatching = False

    # ------------------------------------------------------------------ #

    async def run(self) -> None:
        """Connect and serve until the session ends or a task fails."""
        try:
            from google import genai  # type: ignore
        except ImportError as e:
            raise LiveAgentError(
                "google-genai is not installed. pip install -U google-genai"
            ) from e

        client = genai.Client(api_key=settings.require("GEMINI_API_KEY"))

        try:
            connection = client.aio.live.connect(
                model=self.model, config=self._config())
        except Exception as e:
            if _is_config_rejection(e):
                raise LiveConfigError(str(e)) from e
            raise

        async with connection as session:
            robot_log.event("voice.connect", backend="gemini-live",
                            model=self.model, role=self.role,
                            modality=settings.LIVE_RESPONSE_MODALITY,
                            resumed=self.resumed_from is not None)
            self.connected = True
            status.sound("online")           # buzzer: listening, waiting for a command

            # Spoken BEFORE the microphone opens, so it cannot be streamed to
            # the model as if the operator had said it. Blocking, and the guard
            # after it covers the room's reverb tail.
            if self._announce:
                speech.connected()

            self._open_microphone()
            advance = getattr(self._tools, "advance", None)
            if advance is not None:
                advance()                    # kick any moves queued after a previous task, now that the mic is open
            try:
                # Deliberately not asyncio.TaskGroup: the Pi runs Python 3.10
                # and TaskGroup / except* are 3.11+. asyncio.wait gives the
                # same shape — whichever pump finishes first takes the session
                # down, and the other is cancelled.
                #
                # FIRST_COMPLETED, not FIRST_EXCEPTION. Both pumps are infinite
                # by contract, so either one *returning* is as much a failure as
                # either one raising. FIRST_EXCEPTION degrades to ALL_COMPLETED
                # when nothing raises, which meant a receive loop that quietly
                # ran out of turns left the audio pump shouting into a socket
                # no one was reading, with no error anywhere until the server's
                # keepalive timer killed it 20-40 s later.
                tasks = [
                    asyncio.create_task(self._pump_audio(session),
                                        name="mic-uplink"),
                    asyncio.create_task(self._pump_events(session),
                                        name="events"),
                ]
                # Only when the backend has a feedback channel. LocalMotion
                # does not yet; RosMotion does, and gets the model told what
                # became of every move it asked for.
                tasks.append(asyncio.create_task(self._pump_task(), name="task"))
                if self.route is not None:
                    tasks.append(asyncio.create_task(self._pump_route(), name="route"))
                results = getattr(self._tools.motion, "results", None)
                if results is not None:
                    tasks.append(asyncio.create_task(
                        self._pump_results(session, results), name="results"))
                try:
                    done, pending = await asyncio.wait(
                        tasks, return_when=asyncio.FIRST_COMPLETED)
                except asyncio.CancelledError:
                    # Cancelled from outside (the cancel listener when a task ends): take the
                    # pumps down with us, or they die on the closed socket unretrieved.
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)
                    raise
                for task in pending:
                    task.cancel()
                if pending:
                    await asyncio.gather(*pending, return_exceptions=True)
                for task in done:
                    task.result()          # re-raise the real failure
            finally:
                self._close_microphone()


async def _run_supervised(tools: RobotTools) -> None:
    """Reconnect on failure, with backoff. Motors stop first, every time."""
    backoff = settings.LIVE_RECONNECT_BACKOFF_S
    handle: Optional[str] = None             # session resumption: the conversation to carry on
    while True:
        route = audio_route.use()            # buds if their mic is up, else the camera's
        status.note(f"mic: {route.mode}", 5.0)
        agent = LiveAgent(tools, system_prompt=settings.live_prompt(route.mode),
                          route=route if settings.MIC_MODE == "auto" else None,   # None: no buds checks
                          resume=settings.LIVE_RESUME, resume_handle=handle)
        try:
            await agent.run()
            handle = agent.resume_handle
            if tools.pending is not None:
                while tools.pending is not None:
                    await _run_task(tools)   # the session is closed; reconnect after queued task(s)
                backoff = settings.LIVE_RECONNECT_BACKOFF_S
                continue
            if agent.rerouted:               # buds came or went: brake, reconnect on the other mic
                tools.clear_queue("audio rerouted", reset_active=True)
                tools.motion.stop()
                handle = None                # the other mic has another prompt: start a fresh session
                backoff = settings.LIVE_RECONNECT_BACKOFF_S
                continue
            if agent.go_away:                # session length limit: reconnect straight away
                backoff = settings.LIVE_RECONNECT_BACKOFF_S
                continue
            robot_log.event("session.stop", reason="live session closed")
            status.sound("offline")          # buzzer: no voice until the robot is restarted
            return
        except asyncio.CancelledError:
            raise
        except Exception as e:
            _on_failure(tools, agent, e)
            if tools.pending is not None:    # started from a service while the session was failing: run it now
                await _run_task(tools)
                continue
            robot_log.event("voice.diag", **await asyncio.to_thread(_drop_diagnostics))
            # Resume after a drop; but a resume that never connected (handle expired or
            # refused) is retried as a fresh session, not treated as a bad configuration.
            # After a stuck uplink the server still holds the old session and refuses the resume
            # ("already connected", 0 of 6 worked): go straight to a fresh one.
            handle = agent.resume_handle if agent.connected and "uplink stuck" not in str(e) else None
            if agent.connected:              # it was a healthy session: do not carry old backoff into this drop
                backoff = settings.LIVE_RECONNECT_BACKOFF_S
            if agent.resumed_from is not None and not agent.connected:
                await asyncio.sleep(backoff)
                continue
            if isinstance(e, LiveConfigError) or _is_config_rejection(e):
                # Retrying a rejected configuration just produces the same
                # error forever, braking the motors on every attempt. Say what
                # is wrong once, in terms that name the fix, and stop.
                robot_log.event(
                    "fatal", logging.CRITICAL,
                    cause="live session configuration rejected",
                    model=agent.model,
                    modality=settings.LIVE_RESPONSE_MODALITY,
                    err=str(e)[:300],
                    fix=("native-audio Live models are speech-to-speech and "
                         "only accept AUDIO. Set ROBOT_LIVE_MODALITY=AUDIO — "
                         "the robot stays silent because the returned audio is "
                         "discarded, not played. If the model refuses session "
                         "resumption / compression, set live_resume: false under "
                         "/voice in robot.yaml."),
                )
                raise

        for _ in range(int(backoff * 10)):   # a task started from a service does not wait out the backoff
            if tools.pending is not None:
                break
            await asyncio.sleep(0.1)
        if tools.pending is not None:
            await _run_task(tools)
            backoff = settings.LIVE_RECONNECT_BACKOFF_S
            continue
        backoff = min(backoff * 2, settings.LIVE_RECONNECT_MAX_S)


async def _run_task(tools: RobotTools) -> None:
    """Run the job run_task queued, then answer by gesture: yes / no.

    Called with the Live session already closed. The job blocks (a minute of
    camera frames, or a whole exploration), so it goes to a worker thread.
    Meanwhile the cancel listener (live/cancel_watch.py) listens for "stop";
    a cancelled task is answered with a nod: "yes, stopped".
    """
    task, name = tools.pending
    tools.pending = None
    tools.motion.stop()                      # anything the model had queued yields to the job
    task_cancel.reset()
    robot_log.event("task.start", task=task, name=name)
    listener = None
    if settings.CANCEL_LISTEN:
        from robot_core.live.cancel_watch import watch
        listener = asyncio.create_task(watch(tools.motion), name="cancel-listener")
    try:
        ok = bool(await asyncio.get_running_loop().run_in_executor(
            None, tools.task_runner, task, name))
    except Exception as e:                   # noqa: BLE001
        ok = False
        robot_log.event("task.error", logging.ERROR, task=task, err=f"{type(e).__name__}: {e}")
    finally:
        if listener is not None:             # frees the microphone before the main session reopens
            listener.cancel()
            await asyncio.gather(listener, return_exceptions=True)
    cancelled = task_cancel.requested()
    robot_log.event("task.end", task=task, ok=ok, cancelled=cancelled)

    await tools.dispatch("answer", {"value": "yes" if ok or cancelled else "no"})
    # Let the gesture finish before the microphone reopens, and drop its move
    # results so the next session is not told about them.
    for _ in range(15):                      # 3 s at most (Nov 18: a lost move result held it 20 s)
        if not tools.motion.busy():
            break
        await asyncio.sleep(0.2)
    results = getattr(tools.motion, "results", None)
    while results is not None and not results.empty():
        results.get_nowait()

    if cancelled or not ok:
        tools.clear_queue("task cancelled" if cancelled else "task failed")
    else:
        tools.pop_next_task()                # if another task is queued immediately next, run it now


def _drop_diagnostics() -> Dict[str, Any]:
    """Why might the link have died? Wi-Fi signal and power save, load, the Pi's
    under-voltage/throttle flags. Best effort; run in a thread (subprocesses)."""
    def run(*cmd: str) -> str:
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout
        except Exception:                               # noqa: BLE001
            return ""
    out: Dict[str, Any] = {}
    m = re.search(r"signal:\s*(-?\d+)", run("iw", "dev", "wlan0", "link"))
    out["wifi_dbm"] = int(m.group(1)) if m else None
    m = re.search(r"Power save:\s*(\w+)", run("iw", "dev", "wlan0", "get", "power_save"))
    out["wifi_power_save"] = m.group(1) if m else None
    m = re.search(r"default via (\S+)", run("ip", "route"))      # router answers = Wi-Fi is up, look upstream
    out["gateway_ping"] = bool(m and "1 received" in run("ping", "-c1", "-W1", m.group(1)))
    try:
        with open("/proc/loadavg") as f:
            out["load"] = f.read().split()[:3]
    except OSError:
        out["load"] = None
    m = re.search(r"throttled=(0x[0-9a-fA-F]+)", run("vcgencmd", "get_throttled"))
    out["throttled"] = m.group(1) if m else None
    return out


def _abort_socket(session) -> None:
    """Drop the session's TCP connection without a close handshake (which would
    wait on the same dead link). Best effort: google-genai keeps it in `_ws`."""
    try:
        session._ws.transport.abort()
    except Exception:                                   # noqa: BLE001
        pass


def _spoken_cause(exc: BaseException) -> str:
    """A short phrase naming what broke, for the failure announcement.

    Derived from the exception's class name, split at the capitals, so
    `ConnectionClosedError` is read as "connection closed error" rather than
    as one unpronounceable word. A handful of causes the operator can actually
    act on get a sentence written for them instead.
    """
    name = type(exc).__name__
    friendly = {
        "LiveConfigError": "session configuration rejected",
        "MissingSecret": "the API key is not configured",
        "ConnectionRefusedError": "connection refused",
        "TimeoutError": "the session timed out",
        "OSError": "an audio device error",
    }
    if name in friendly:
        return friendly[name]
    words = re.findall(r"[A-Z]+(?![a-z])|[A-Z][a-z]*|[a-z]+", name)
    return " ".join(w.lower() for w in words) if words else "an unknown error"


def _on_failure(tools: RobotTools, agent: LiveAgent, exc: BaseException) -> None:
    """Order matters: brake, tear down, THEN speak."""
    try:
        tools.clear_queue("voice session dropped", reset_active=True)
        tools.motion.stop()
    except Exception:
        pass
    robot_log.event("voice.drop", logging.ERROR,
                    err=f"{type(exc).__name__}: {exc}")
    # Safe to speak now: the session is gone, so nothing is listening.
    #
    # The exception type is the description rather than str(exc): the message
    # can be a wrapped multi-line server payload, and a robot reading a JSON
    # blob aloud tells the operator less than "connection closed error" does.
    # The full text is already in logs.json on the line above.
    speech.error(_spoken_cause(exc))


def run_live_agent(motion, task_runner=None, head=None) -> None:
    """Blocking entrypoint. `motion` is a MotionBackend (robot_core/motion.py).

    Does not close the backend — whoever built it owns it. In the ROS build
    that is the voice node, which needs its action clients to outlive one
    session so the supervisor can reconnect without rebuilding them.

    `task_runner(task, name) -> bool` runs the jobs `run_task` asks for
    (enroll_face, match_face, explore); without one the tool refuses.
    """
    global _tools
    tools = _tools = RobotTools(motion, task_runner, head)
    # RosMotion pushes move results onto the loop it was built with (call_soon_threadsafe):
    # run the session on that same loop, or the results never arrive and the queue stalls.
    loop = getattr(motion, "_loop", None)
    try:
        if loop is not None:
            loop.run_until_complete(_run_supervised(tools))
        else:
            asyncio.run(_run_supervised(tools))
    except KeyboardInterrupt:
        robot_log.event("session.stop", reason="keyboard interrupt")
    finally:
        try:
            motion.stop()
        except Exception:
            pass
