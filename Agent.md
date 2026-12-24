# Product-owner review log

Maintained by the scheduled review task. Not for coding agents (see AGENTS.md).

**Last run:** 2026-12-22

## Reviewed

| Repo | Path / scope | Date | Status |
|---|---|---|---|
| Robot-RPi-Core | uncommitted (agy): ESP32 firmware swap, power/toggle modes, UART2, lens correction, camera_tilt_offset, explore mission (orbit_near, stuck back-out), ToF timeout, nav_bump_g, tof_floor | 2026-12-22 | reviewed, concerns below |
| Vision-And-Planning | uncommitted (agy): TSDF/recon build endpoints removed (MapAnything), camera_tilt_offset + hfov per frame, follow ToF preference, recon frame adoption on merge/name | 2026-12-22 | OK — contract matches Pi side |
| Monitoring-Service | uncommitted: calibrate_and_apply camera (lens) -> robot.yaml camera_K/dist/model; new test_* scripts | 2026-12-22 | skimmed; keys match lens.py |
| Web-App | files changed Nov 26–Dec 1 (MapAnything Build 3-D, routes, WallView) | 2026-12-22 | OK — reads maps/recon/<name>-m<i>.ply/.status.json as Vision README says |

## Open concerns

- **start_robot.sh Mode A loop/poweroff** (RPi-Core): any explorer exit (incl. vision service down at start) ends the launch → `task-done` → Pi powers off. If `ros2 launch` exits non-zero, `set -e` skips task-done and systemd `Restart=on-failure` reruns auto → explore again (possible relaunch loop).
- **Lens correction CPU** (RPi-Core `sensors/camera.py`): once camera_K is set, every 1920x1080 frame is cv2.remap'ed on the Pi 4 (cost vs. "keep Pi load minimal"); `lores` is made from the *uncorrected* frame, so lores and main differ in geometry.
- **Velocity feed-forward not re-tuned** (robot.yaml): velocity_pwm_min/per_mps still at old values after moving DRV8871s to direct 3S LiPo; run `calibrate_and_apply.py drive` before driving.
- **orbit_near_m: 1.5 default** (explore): Phase A now photographs plants mid-mapping, a shift from the "map cleanly first, orbit in Phase B" split (`orbit_after_map`); confirm intended. Camera pans per scan half 3→5 also slows anchor scans.
- Minor: ESP32 power state written to /tmp/robot-esp32-power.json every 1 s (SD writes if /tmp isn't tmpfs). Vision settings.py comment says camera_tilt_offset is "not for SLAM" but nav_api now feeds it to vslam.

## Docs updated

| Date | File | Reason |
|---|---|---|
| 2026-12-22 | Robot-RPi-Core/README.md | start_robot.sh default is now auto (ESP32 toggle), not Mode B |
| 2026-12-22 | Robot-RPi-Core/README-SETUP.md | Arduino flash section → ESP32 firmware/esp32, v11 stamp, /dev/serial0; hand-run uses `command` |
| 2026-12-22 | Robot-RPi-Core/docs/PLAN.md | layout tree firmware path; as-built note: Mode A powers off after explore |

## Next up

- Commit the agy changes, then start Step-3 rotation: `robot_core/nav/controller.py` + `nav/costmap.py` (core navigation), then `robot_core/follow.py`, `robot_core/power.py`, `terrain.py`.
- Web-App baseline for next run: changes after 2026-12-22.
