"""Pi power-dip watcher: spots under-voltage, says what the robot was doing, and
leaves one small note so the next boot can show it even if the dip reset the Pi.

The firmware keeps a live flag for "supply below ~4.63 V right now" (bit 0 of
get_throttled). We poll it ~5x a second: each rise is one dip. The sticky "has
happened since boot" bit cannot count repeats, so it is used only once, at start.

The cause is a rule-of-thumb guess from what the robot was doing, not a measurement.
"""

from __future__ import annotations

import json
import logging
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from robot_core import robot_log, status

log = logging.getLogger(__name__)

SYSFS = "/sys/devices/platform/soc/soc:firmware/get_throttled"
UV_NOW, CAPPED_NOW, THROTTLED_NOW, HOT_NOW, UV_EVER = 1 << 0, 1 << 1, 1 << 2, 1 << 3, 1 << 16
LAST_FILE = Path.home() / ".cache" / "robot-lastdip.json"
WRITE_EVERY_S = 10.0                                         # at most one SD write per 10 s


def read_flags() -> Optional[int]:
    try:
        return int(Path(SYSFS).read_text().strip(), 0)
    except (OSError, ValueError):
        pass
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1).stdout
        return int(out.split("=")[1].strip(), 0)
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return None


def cpu_temp_c() -> Optional[float]:
    try:
        return int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000.0
    except (OSError, ValueError):
        return None


def classify(task: str, tool: str, detail: str, uptime_s: float,
             battery: Optional[float] = None, temp_c: Optional[float] = None) -> str:
    """Short guess at why the supply dipped (at most 6 words)."""
    doing = f"{tool} {detail}".lower()
    first = tool.split(" ")[0] if tool else ""
    if uptime_s < 90:
        return "right after boot"
    if battery is not None and battery < 20:
        return "low battery"
    if temp_c is not None and temp_c >= 80:
        return "cpu hot"
    if first in ("drive", "turn", "stop") or "driv" in doing or "moving" in doing:
        return "wheels drawing current"
    if tool.startswith("look") or "head" in doing:
        return "head servo moving"
    if task:
        return "camera and vision load"
    return "idle, check supply"


class PowerMonitor:
    def __init__(self, board: status.Board = status.BOARD, read: Callable[[], Optional[int]] = read_flags,
                 battery_read: Optional[Callable[[], object]] = None,        # -> BatteryState (percent, volts, amps)
                 last_file: Path = LAST_FILE, poll_s: float = 0.2,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.board, self._read, self._battery, self.last_file = board, read, battery_read, Path(last_file)
        self.poll_s, self._clock = poll_s, clock
        self.dips, self._flags, self._started, self._dip_at = 0, 0, False, 0.0
        self._warned = False
        self._last_write = float("-inf")
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def show_last_boot(self) -> None:
        """Show (once) the note the previous run left behind, then remove it."""
        try:
            d = json.loads(self.last_file.read_text())
            self.last_file.unlink()
            status.note(f"last dip: {d['cause']}", 60)
            robot_log.event("power.lastdip", logging.WARNING, **d)
        except (OSError, ValueError, KeyError):
            pass

    def poll_once(self) -> None:
        flags = self._read()
        if flags is None:
            return
        new = flags & ~self._flags if self._started else flags & (UV_NOW | CAPPED_NOW | THROTTLED_NOW | HOT_NOW)
        if not self._started and flags & UV_EVER and not flags & UV_NOW:
            status.error("P02")                              # a dip happened before we were watching
            robot_log.event("power.earlier", logging.WARNING, flags=hex(flags), temp_c=cpu_temp_c())
        self._started, old = True, self._flags
        self._flags = flags
        if new & UV_NOW:
            self.dips += 1
            self._on_dip()
        elif old & UV_NOW and not flags & UV_NOW:
            status.power("OK", self.dips)
            robot_log.event("power.clear", dips=self.dips, secs=round(self._clock() - self._dip_at, 1))
        for bit, code in ((CAPPED_NOW, "P04"), (THROTTLED_NOW, "P03"), (HOT_NOW, "P05")):
            if new & bit:
                status.error(code)
                robot_log.event("power.flag", logging.WARNING, code=code, flags=hex(flags), temp_c=cpu_temp_c())

    def _on_dip(self) -> None:
        b = self.board
        battery = b.battery                                   # last PiSugar reading, never waits on it
        cause = classify(b.task, b.tool, b.detail, self._clock() - b.t0, battery, cpu_temp_c())
        status.error("P01", cause)
        status.power("DIP", self.dips)
        now = self._dip_at = self._clock()
        robot_log.event("power.dip", logging.WARNING, n=self.dips, cause=cause, task=b.task, tool=b.tool,
                        detail=b.detail, battery=battery, volts=b.volts, amps=b.amps, temp_c=cpu_temp_c(), flags=hex(self._flags),
                        uptime_s=round(now - b.t0))
        if now - self._last_write >= WRITE_EVERY_S:
            self._last_write = now
            try:                                              # one small overwrite, never a growing log
                self.last_file.parent.mkdir(parents=True, exist_ok=True)
                tmp = self.last_file.with_suffix(".tmp")
                tmp.write_text(json.dumps({"cause": cause, "task": b.task, "tool": b.tool}))
                os.replace(tmp, self.last_file)
            except OSError:
                log.exception("power: could not save the dip note")

    def start(self) -> None:
        self.show_last_boot()
        self._thread = threading.Thread(target=self._loop, name="power", daemon=True)
        self._thread.start()
        if self._battery:
            threading.Thread(target=self._battery_loop, name="pisugar", daemon=True).start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.is_set():
            self.poll_once()
            self._stop.wait(self.poll_s)

    def _battery_loop(self) -> None:
        """ESP32 3S LiPo (or PiSugar fallback) volts / percent every 2 s, on its own
        thread so a slow read never delays dip detection. Unreadable shows as --."""
        while not self._stop.is_set():
            try:
                s = self._battery()
                status.battery(s.percent, s.volts, s.amps)
                if not getattr(s, "ok", True) and not self._warned:
                    self._warned = True
                    log.warning("power: battery telemetry not reachable (ESP32 H frame / PiSugar), showing --")
            except Exception:                                  # noqa: BLE001
                status.battery()
            self._stop.wait(2.0)


# ---------------------------------------------------------------- ESP32 toggle mode & clean shutdown


def _power_config(yaml_path: Optional[Path] = None) -> dict:
    from robot_core import settings

    cfg = {
        "serial_port": settings.SERIAL_PORT,
        "baud": settings.BAUD_RATE,
        "esp32_power_mode": True,
        "esp32_halt_enabled": True,
    }
    path = Path(yaml_path) if yaml_path else Path(settings.ROBOT_YAML)
    try:
        import yaml

        data = yaml.safe_load(path.read_text()) or {}
        dt = (data.get("/drivetrain") or {}).get("ros__parameters") or {}
        for k in ("serial_port", "baud", "esp32_power_mode", "esp32_halt_enabled"):
            if k in dt:
                cfg[k] = dt[k]
    except Exception:  # noqa: BLE001 — never block boot
        pass
    return cfg


def _open_uart(port: str, baud: int, timeout: float = 0.05):
    import serial

    ser = serial.Serial(port=port, baudrate=int(baud), timeout=timeout)
    try:
        ser.dtr = False
        ser.rts = False
    except Exception:  # noqa: BLE001 — /dev/serial0 has no DTR/RTS lines
        pass
    return ser


def probe_esp32_mode(
    port: Optional[str] = None,
    baud: Optional[int] = None,
    timeout_s: float = 10.0,
    yaml_path: Optional[Path] = None,
) -> str:
    """Query ESP32 toggle position at boot before ROS opens the serial port.

    Returns "explore" (Mode A), "command" (Mode B, or esp32_power_mode off), "off" (Center OFF),
    or "none" (no answer: the toggle is unknown, so start nothing).
    """
    from robot_core import battery
    from robot_core.drivetrain.serial_protocol import FrameParser, encode_frame, parse_body

    cfg = _power_config(yaml_path)
    if not cfg.get("esp32_power_mode", True):
        return "command"

    p, b = port or str(cfg["serial_port"]), int(baud or cfg["baud"])
    try:
        ser = _open_uart(p, b)
    except Exception as exc:  # noqa: BLE001
        log.warning("power: cannot open %s for mode probe (%s)", p, exc)
        return "none"

    parser = FrameParser()
    deadline = time.monotonic() + max(0.2, float(timeout_s))
    next_send = 0.0
    try:
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_send:
                ser.write(encode_frame("G,1"))
                ser.flush()
                next_send = now + 0.4
            chunk = ser.read(256)
            if not chunk:
                continue
            for body in parser.feed(chunk):
                msg = parse_body(body)
                if msg is None or msg.kind != "H" or len(msg.args) < 3:
                    continue
                mode = msg.args[0].strip().upper()
                try:
                    raw_mv = int(msg.args[1])
                    vbat_mv = raw_mv if raw_mv >= 0 else None
                except ValueError:
                    vbat_mv = None
                pstate = msg.args[2].strip().upper()
                battery.write_esp32_state(mode, vbat_mv, pstate)
                if mode == "A":
                    return "explore"
                if mode == "O":
                    return "off"
                return "command"
    except Exception as exc:  # noqa: BLE001
        log.warning("power: mode probe failed (%s)", exc)
    finally:
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass
    return "none"


def send_task_done(
    port: Optional[str] = None,
    baud: Optional[int] = None,
    timeout_s: float = 1.0,
    yaml_path: Optional[Path] = None,
) -> bool:
    """Send $K,1*CS to ESP32 after Mode A explore exits cleanly."""
    from robot_core.drivetrain.serial_protocol import FrameParser, encode_frame, parse_body

    cfg = _power_config(yaml_path)
    p, b = port or str(cfg["serial_port"]), int(baud or cfg["baud"])
    try:
        ser = _open_uart(p, b)
    except Exception as exc:  # noqa: BLE001
        log.warning("power: cannot open %s to send task-done (%s)", p, exc)
        return False

    parser = FrameParser()
    deadline = time.monotonic() + max(0.2, float(timeout_s))
    try:
        ser.write(encode_frame("K,1"))
        ser.flush()
        while time.monotonic() < deadline:
            chunk = ser.read(128)
            if not chunk:
                continue
            for body in parser.feed(chunk):
                msg = parse_body(body)
                if msg is not None and msg.kind == "A" and msg.seq == 1:
                    return True
    except Exception:  # noqa: BLE001
        pass
    finally:
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass
    return False


def trigger_poweroff(
    reason: str = "ESP32",
    halt_enabled: bool = True,
    runner: Optional[Callable[[], None]] = None,
) -> bool:
    """Show shutdown status on OLED, log it, and run `sudo -n systemctl poweroff`."""
    status.task("shutting down")
    status.detail(reason.lower().replace("_", " "))
    if "LOW_BAT" in reason.upper():
        status.error("B01", "low 3S LiPo")
    robot_log.event("power.esp32_halt", logging.WARNING, reason=reason, halt_enabled=halt_enabled)
    if not halt_enabled:
        log.warning("power: halt requested (%s) but esp32_halt_enabled=false; staying awake", reason)
        return False
    try:
        if runner is not None:
            runner()
        else:
            subprocess.run(["sudo", "-n", "systemctl", "poweroff"], check=True, timeout=20)
        return True
    except Exception as exc:  # noqa: BLE001
        status.error("X01", "shutdown failed")
        robot_log.event("power.shutdown", logging.ERROR, err=str(exc), reason=reason)
        log.error("power: poweroff failed: %s", exc)
        return False


if __name__ == "__main__":
    import sys

    cmd = sys.argv[1].strip().lower() if len(sys.argv) > 1 else "mode"
    cfg = _power_config()
    if cmd == "mode":
        mode = probe_esp32_mode()
        print(mode, flush=True)
        if mode == "none":
            robot_log.setup()
            log.warning("power: no toggle answer from the ESP32 - robot not started")
    elif cmd == "task-done":
        send_task_done()
        trigger_poweroff("MODE_A_DONE", halt_enabled=bool(cfg.get("esp32_halt_enabled", True)))
    elif cmd == "poweroff":
        why = sys.argv[2] if len(sys.argv) > 2 else "SWITCH_OFF"
        trigger_poweroff(why, halt_enabled=bool(cfg.get("esp32_halt_enabled", True)))
    else:
        print("Usage: python -m robot_core.power [mode|task-done|poweroff]", file=sys.stderr)
        raise SystemExit(2)
