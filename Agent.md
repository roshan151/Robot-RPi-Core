# Product-owner review log

Maintained by the scheduled review task. Not for coding agents (see AGENTS.md).

**Last run:** 2027-01-01 (on-demand re-check; staged, uncommitted RPi-Core changes reviewed)

## Reviewed

| Repo | Path / scope | Date | Status |
|---|---|---|---|
| Robot-RPi-Core | agy work up to Dec 22 (ESP32 swap, power/toggle modes, lens, explore mission, ToF) — now committed | 2026-12-22 | reviewed, concerns below |
| Robot-RPi-Core | commits Dec 24–31: ESP32 wake on Pi-alive, power.py probe "none" → start nothing, tilt_invert false, camera_rotate_deg −90 (portrait 1080×1920, hfov 50.5), tof_tilt 180, enroll lost-face search, follow search-turn hold, room-mic "Robin" rule relaxed, USB camera read retry | 2026-12-31 | reviewed; geometry consistent end to end (Pi + Vision use frame width + per-frame hfov); concerns below |
| Vision-And-Planning | uncommitted (files ≤ Dec 1): TSDF/recon removed (MapAnything), tilt offset + hfov per frame, follow ToF preference | 2026-12-22 | OK; unchanged since, still uncommitted |
| Monitoring-Service | uncommitted (files ≤ Dec 20): calibrate_and_apply camera lens, new test_* scripts | 2026-12-22 | OK; unchanged since, still uncommitted |
| Web-App | files changed Nov 26–Dec 1 | 2026-12-22 | OK; nothing newer on Dec 31 |
| Robot-RPi-Core | staged Jan 1: ESP32 VBAT divider 25k, cancel phrases ("Robin, stop"), reflex reverse-trip mark + recover reset, imu_axes x/y flipped, camera_tilt_offset 1.0, tilt_center_us 1259, tof_self_zones rows 4–7 <0.24 m, calibrate_pi keys | 2027-01-01 | OK to push; concerns below |
| Vision-And-Planning | follow.py `tallest_m` range refusal (Jan 1) | 2027-01-01 | OK |
| Monitoring-Service | new triage.py (read-only, git --no-optional-locks), test_replay tweak | 2027-01-01 | OK; README covers it |
| Robot-RPi-Core | `robot_core/nav/costmap.py` (371 lines, full read) + its callers in controller.py (`_ingest`, `_floor_cap`) | 2026-12-31 | OK; docs fixed (TF-Luna not fitted, ToF floor/drops); one concern below |

## Open concerns

- **Room-mic "Robin" rule relaxed** (RPi-Core `settings.py` ROOM_MIC_RULE, Dec 31): follow-ups, face requests and sound-alikes now act without the name; recorded decision was "room mic: only acts when addressed as Robin" (stop exempt). Confirm intended; more TV/bystander false triggers possible (moving still needs the name).
- **start_robot.sh Mode A** (RPi-Core): any explorer exit (incl. vision service down) → task-done → Pi powers off; a non-zero `ros2 launch` exit under `set -e` skips task-done and systemd reruns auto → possible explore relaunch loop. (No-ESP32-answer now exits 1 and systemd retries, intentional.)
- **Pi CPU per frame** (RPi-Core `sensors/camera.py`): every 1080p frame is now cv2.rotate'd (−90) and, once camera_K is set, cv2.remap'ed; weigh against "keep Pi load minimal". Lens calibration must be redone in portrait (an old landscape calib is skipped with a warning).
- **Follow search turn** (RPi-Core `follow.py`): up to 10 s (TURN_S) of frames ignored while turning; a person reappearing is not tracked until the turn ends.
- **Portrait vs old data** (Vision): VS_CAMERA_CALIB_W/H default 1920×1080 — if fx/fy are ever set via env, vslam scales them non-uniformly onto 1080×1920 frames; saved visual-SLAM/recon data from landscape frames may not relocalise well.
- **Velocity feed-forward not re-tuned** after DRV8871s went to direct 3S LiPo (robot.yaml velocity_pwm_*); run `calibrate_and_apply.py drive`. Battery also reported failing Dec 30.
- **orbit_near_m: 1.5** (explore Phase A photographs mid-mapping vs. "map first, orbit in Phase B"): confirm intended.
- **Floor memory never fades** (RPi-Core `nav/costmap.py`): `self.floor` (what `floor_reach`/`_floor_cap` trusts to drive onto, and what vetoes drop marks in a 3x3 patch) has no time decay, unlike evidence (`tau_s` 60 s, "the odometry frame drifts"). After long stands/spins in explore, floor seen minutes ago at a drifted spot can still read as drivable near a stair edge. Consider fading or clearing it with the same tau.
- **Drop detection is ToF-only now** (robot.yaml `tfluna_fitted: false`, `tof_floor: true`): recorded decision was "drop detection is the TF-Luna's job only"; later (Nov 20) questioned the TF-Luna. Confirm the ToF-only floor guard is the intended setup.
- **tof_self_zones now masks most of rows 4–7 under 0.24 m** (robot.yaml, Jan 1): the mask is in the sensor's frame at every tilt and pan, so anything within ~10 cm of the nose in the lower half of the ToF view is invisible to the reflex and costmap; only bump/stall catches it. A workaround for the new case showing in the ToF view. Better: fix the case/head geometry, or mask only at the tilts where the case is in view.
- **imu_axes flipped x and y** (Jan 1, pitch was inverted): roll's sign flips too. Re-run `calibrate_and_apply.py imu` to confirm roll,. (`imu_pitch_offset_deg` set to 0.0 on Roshan's request, Jan 1: IMU lies flat; calibrate later.)
- Minor: robot.yaml tilt_invert comment still says "flipped"; /tmp/robot-esp32-power.json written every 1 s; Vision settings.py says camera_tilt_offset "not for SLAM" but vslam uses it.

## Docs updated

| Date | File | Reason |
|---|---|---|
| 2026-12-22 | README.md, README-SETUP.md, docs/PLAN.md | start_robot auto mode, ESP32 flashing, Mode A poweroff |
| 2026-12-31 | docs/EXPLORE-DESIGN.md | camera upright row: USB 180° in software + camera_rotate_deg −90 → portrait frames, hfov across the picture |
| 2027-01-01 | README.md | VBAT sense divider 100k/27k → 100k/25k (matches esp32.ino) |
| 2026-12-31 | docs/PLAN.md, docs/VISION-DESIGN.md | Sensors amendment: TF-Luna not fitted; gimbal ToF floor guard + drop marks (tof_floor) |
| 2026-12-31 | docs/USB-CAMERA-MIC.md | room-mic rule exceptions (follow-ups, face requests); hfov measurement note for the rotated camera |

## Next up

- Step-3 rotation: `robot_core/nav/controller.py` (958 lines: split over two runs, lines 1–480 then 480–958), then `nav/dwa.py` + `reflex.py`, `robot_core/power.py` (full read), `terrain.py`.
- Baselines for next run: RPi-Core HEAD 6848937; Web-App changes after 2026-12-31.
