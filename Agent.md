# Product-owner review log

Maintained by the scheduled review task. Not for coding agents (see AGENTS.md).

**Last run:** 2026-12-31

## Reviewed

| Repo | Path / scope | Date | Status |
|---|---|---|---|
| Robot-RPi-Core | agy work up to Dec 22 (ESP32 swap, power/toggle modes, lens, explore mission, ToF) — now committed | 2026-12-22 | reviewed, concerns below |
| Robot-RPi-Core | commits Dec 24–31: ESP32 wake on Pi-alive, power.py probe "none" → start nothing, tilt_invert false, camera_rotate_deg −90 (portrait 1080×1920, hfov 50.5), tof_tilt 180, enroll lost-face search, follow search-turn hold, room-mic "Robin" rule relaxed, USB camera read retry | 2026-12-31 | reviewed; geometry consistent end to end (Pi + Vision use frame width + per-frame hfov); concerns below |
| Vision-And-Planning | uncommitted (files ≤ Dec 1): TSDF/recon removed (MapAnything), tilt offset + hfov per frame, follow ToF preference | 2026-12-22 | OK; unchanged since, still uncommitted |
| Monitoring-Service | uncommitted (files ≤ Dec 20): calibrate_and_apply camera lens, new test_* scripts | 2026-12-22 | OK; unchanged since, still uncommitted |
| Web-App | files changed Nov 26–Dec 1 | 2026-12-22 | OK; nothing newer on Dec 31 |

## Open concerns

- **Room-mic "Robin" rule relaxed** (RPi-Core `settings.py` ROOM_MIC_RULE, Dec 31): follow-ups, face requests and sound-alikes now act without the name; recorded decision was "room mic: only acts when addressed as Robin" (stop exempt). Confirm intended; more TV/bystander false triggers possible (moving still needs the name).
- **start_robot.sh Mode A** (RPi-Core): any explorer exit (incl. vision service down) → task-done → Pi powers off; a non-zero `ros2 launch` exit under `set -e` skips task-done and systemd reruns auto → possible explore relaunch loop. (No-ESP32-answer now exits 1 and systemd retries, intentional.)
- **Pi CPU per frame** (RPi-Core `sensors/camera.py`): every 1080p frame is now cv2.rotate'd (−90) and, once camera_K is set, cv2.remap'ed; weigh against "keep Pi load minimal". Lens calibration must be redone in portrait (an old landscape calib is skipped with a warning).
- **Follow search turn** (RPi-Core `follow.py`): up to 10 s (TURN_S) of frames ignored while turning; a person reappearing is not tracked until the turn ends.
- **Portrait vs old data** (Vision): VS_CAMERA_CALIB_W/H default 1920×1080 — if fx/fy are ever set via env, vslam scales them non-uniformly onto 1080×1920 frames; saved visual-SLAM/recon data from landscape frames may not relocalise well.
- **Velocity feed-forward not re-tuned** after DRV8871s went to direct 3S LiPo (robot.yaml velocity_pwm_*); run `calibrate_and_apply.py drive`. Battery also reported failing Dec 30.
- **orbit_near_m: 1.5** (explore Phase A photographs mid-mapping vs. "map first, orbit in Phase B"): confirm intended.
- Minor: robot.yaml tilt_invert comment still says "flipped"; /tmp/robot-esp32-power.json written every 1 s; Vision settings.py says camera_tilt_offset "not for SLAM" but vslam uses it.

## Docs updated

| Date | File | Reason |
|---|---|---|
| 2026-12-22 | README.md, README-SETUP.md, docs/PLAN.md | start_robot auto mode, ESP32 flashing, Mode A poweroff |
| 2026-12-31 | docs/EXPLORE-DESIGN.md | camera upright row: USB 180° in software + camera_rotate_deg −90 → portrait frames, hfov across the picture |
| 2026-12-31 | docs/USB-CAMERA-MIC.md | room-mic rule exceptions (follow-ups, face requests); hfov measurement note for the rotated camera |

## Next up

- Step-3 rotation: `robot_core/nav/controller.py` + `nav/costmap.py` (core navigation), then `robot_core/power.py` (full read), `terrain.py`.
- Baselines for next run: RPi-Core HEAD 6848937; Web-App changes after 2026-12-31.
