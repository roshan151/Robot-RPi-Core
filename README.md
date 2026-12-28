# Robot-RPi-Core — Rebuild Guide & Hardware Reference

A tracked Raspberry Pi 4B robot that listens (Gemini Live voice), sees (USB HDR camera + 8×8 ToF on a pan/tilt head), and maps rooms autonomously.

* **Raspberry Pi 4B** — ROS 2 Jazzy (`ros2_ws/`) + plain-Python core (`robot_core/`), voice, camera, head gimbal, IMU, 8×8 ToF, OLED, buzzer.
* **ESP32-WROOM-32** (`firmware/esp32/esp32.ino`) — Real-time drivetrain (2× DRV8871, quadrature encoders, PID, TF-Luna drop sensor) **and** Pi power/battery manager (3S LiPo monitor, 3-pin mode switch, `GLOBAL_EN` wake).
* **Mac mini** (`Vision-And-Planning` repo) — Heavy vision (YOLO, faces, plants, SLAM, Theta* global planning). The Pi stores no maps or photos.

> Before changing hardware, sensors, or navigation, read [AGENTS.md](AGENTS.md). For first-time OS installation, see [README-SETUP.md](README-SETUP.md).

<details>
<summary>Robot Photos (Top / Side / Front)</summary>

![Top](https://github.com/user-attachments/assets/65aa1004-ad71-4d3f-be6d-fdf788f3cd46)
![Side](https://github.com/user-attachments/assets/65aa1004-c084-4d42-8a80-22c9ce910a82)
![Front](https://github.com/user-attachments/assets/65aa1004-b8d2-4fd7-ae23-dbf517e464cc)

</details>

---

## 1. Bill of Materials (Current Build)

| Subsystem | Components |
|---|---|
| **Power** | 3S LiPo `11.1 V` nom (`9.9–12.6 V`, `2200 mAh`, `50C`, XT60), `10 A` inline blade fuse, ≥`15 A DC` latching Main Kill Switch, **Buck #1** (`5 V ≥ 3 A` 4-terminal for ESP32 + servos), **Buck #2** (`5 V ≥ 5 A` 4-terminal for Pi 4B, trimmed to `5.05–5.10 V`) |
| **Compute & Control** | Raspberry Pi 4B (64-bit OS Trixie), ESP32-WROOM-32 DevKit, `1× 2N2222A` NPN (Pi wake on `GLOBAL_EN`), `1×` 3-pin SPDT `ON–OFF–ON` toggle switch |
| **Drivetrain** | `2×` DRV8871 motor drivers (`ILIM ≈ 2.1 A` via `30 kΩ`), `2×` `12 V 130 RPM` geared DC motors with TSINY-8370 Hall quadrature encoders, TF-Luna forward drop sensor (I2C `0x10`) |
| **Head & Sensors** | `2×` SG90 micro servos (pan/tilt), U20CAM-1080P USB HDR camera (with built-in mic), DFRobot Fermion 10-DOF IMU (`BMI323`, I2C `0x69` on chassis), DFRobot Gravity 8×8 ToF (`SEN0628`, I2C `0x33` on head), 2.42" SSD1309 SPI OLED, passive buzzer |
| **Passives** | **Caps:** `1–2× 1000 µF ≥ 25 V` (DRV8871 rail), `1× 1000 µF ≥ 10 V` (Buck #2 Pi `OUT`), `1× 1000 µF ≥ 10 V` (Buck #1 `OUT`), `100 nF` ceramic (each DRV8871 `VM`, motor terminals, ESP32 `VIN`, divider/switch filter). **Resistors:** `1 kΩ` (×4), `4.7 kΩ` (×2), `10 kΩ` (×6), `20 kΩ` (×1), `27 kΩ` (×1), `100 kΩ` (×1), `100 Ω` (×1 buzzer) |

---

## 2. Power Distribution & Loop-Free Star Ground

### Positive Power Path (`VBAT_SW`)
```
3S LiPo (+) ──[ 10A Fuse ]──[ ≥15A Kill Switch ]──→ VBAT_SW (+11.1V junction)
                                                       ├── 16 AWG ──→ DRV8871 Left VM  (+ 1000µF ≥25V, 100nF)
                                                       ├── 16 AWG ──→ DRV8871 Right VM (+ 1000µF ≥25V, 100nF)
                                                       ├── 18 AWG ──→ Buck #2 IN+ ──→ 5.05V 5A OUT+ (+ 1000µF 10V) → Pi 4B
                                                       ├── 18 AWG ──→ Buck #1 IN+ ──→ 5.0V ≥3A OUT+ (+ 1000µF 10V) → ESP32 VIN, TF-Luna +5V, Servos +5V
                                                       └── 24 AWG ──→ [100kΩ] → ESP32 GPIO36 (VP) → [27kΩ] → GND  (VBAT_SENSE)
```

*(Future Phase 2 auto-docking: splice a `3S 20A BMS` + `SB1045` blocking Schottky + `12.6 V` CC/CV dock charger between the LiPo and the `10 A` fuse, and wire `DOCK+` via a `100 kΩ / 27 kΩ` divider to reserved ESP32 `GPIO39 (VN)`.)*

### Loop-Free Star Ground (5 Spokes Only)
On standard non-isolated bucks, `IN−` and `OUT−` are already bonded internally (`0 Ω`). **Only `IN−` goes to the Star Ground Hub; never run a second wire from `OUT−` back to the Star Hub.**

```
3S LiPo (−) ──(Spoke 0, 16 AWG)──→ ★ STAR GROUND HUB ★
                                      ├── Spoke 1 (18 AWG) ──→ Buck #2 IN− ══(0Ω)══ OUT− ──→ Pi 4B GND (+ 1000µF −)
                                      ├── Spoke 2 (18 AWG) ──→ Buck #1 IN− ══(0Ω)══ OUT− ──→ ESP32 GND, Servos GND, 2N2222A E, Toggle COM, Dividers (−)
                                      ├── Spoke 3 (16 AWG) ──→ Left  DRV8871 GND
                                      └── Spoke 4 (16 AWG) ──→ Right DRV8871 GND
```

---

## 3. ESP32-WROOM-32 Wiring (Drivetrain + Power Manager)

**Authoritative pinout:** `firmware/esp32/esp32.ino`.  
**Forbidden ESP32 pins (never use):** `GPIO0, 2, 5, 12, 15` (boot straps), `GPIO6–11` (internal flash), `GPIO1/3` (USB UART0).

| Function | ESP32 Pin | Connects To | Notes / Resistors |
|---|---|---|---|
| **Left DRV8871** | `GPIO25`, `GPIO26` | Left `IN1`, `IN2` | PWM; DRV8871 accepts 3.3 V logic natively |
| **Right DRV8871** | `GPIO32`, `GPIO33` | Right `IN2`, `IN1` ⚠ | **Intentionally swapped** (mirror-mounted motor; see Caveats) |
| **Left Encoder** | `GPIO18` (A), `GPIO34` (B) | TSINY Yellow (A), White (B) | Power Blue `Vcc` from **ESP32 `3.3 V`** (NEVER 5 V!); Green → GND |
| **Right Encoder** | `GPIO19` (A), `GPIO35` (B) | TSINY Yellow (A), White (B) | Power Blue `Vcc` from **ESP32 `3.3 V`**; `ENC_R_INVERT 1` in firmware |
| **TF-Luna (I2C)** | `GPIO21` (SDA), `GPIO22` (SCL) | TF-Luna pins 2 & 3 (`0x10`) | `+5 V` from Buck #1, `GND` & `CFG` → GND, **`4.7 kΩ` pull-ups to `3.3 V`** |
| **Pi UART2** | `GPIO17` (TX2), `GPIO16` (RX2) | Pi `GPIO15` (RXD), `GPIO14` (TXD) | **`1 kΩ` series resistor** on both lines; tri-state when Pi halted |
| **Pi Wake (`GLOBAL_EN`)** | `GPIO27` (`D27`, RTC) | `2N2222A` Base (`1 kΩ` + `10 kΩ` PD) | `C` → Pi **`J2 GLOBAL_EN`** (square pad, ~5 V); `E` → `ESP32 GND`. Pulse `100 ms HIGH` to boot halted Pi |
| **Pi Alive / Halt Ack** | `GPIO23` | Pi `GPIO24` (pin 18) | `1 kΩ` series + `10 kΩ` pull-down; drops `LOW` when Linux finishes unmounting SD |
| **3-Pin Toggle Switch** | `GPIO13` (Mode A), `GPIO14` (Mode B) | SPDT `ON–OFF–ON` outer pins | Center `COM` → `ESP32 GND`; `INPUT_PULLUP` + `100 nF` debounce. Both `HIGH` = Center OFF |
| **3S LiPo Voltage** | `GPIO36` (`VP`, ADC1) | `VBAT_SW` divider midpoint | `100 kΩ` top / `27 kΩ` bottom + `100 nF` (`12.6 V → 2.68 V`, `9.9 V → 2.10 V`) |
| **Dock Sense (Phase 2)** | `GPIO39` (`VN`, ADC1) | Reserved for `DOCK+` divider | `100 kΩ` / `27 kΩ` + `100 nF` |

```
2N2222A Wake Circuit (check package: PN2222A = E-B-C, P2N2222A = C-B-E):
ESP32 D27 ─┬─[1kΩ]─→ 2N2222A Base (B)     Collector (C) ─→ Pi 4B J2 GLOBAL_EN (square pad)
        [10kΩ]                             Emitter   (E) ─→ ESP32 GND
           └───────→ ESP32 GND
```

---

## 4. Raspberry Pi 4B Wiring (40-Pin Header + `J2`)

| Subsystem | Pi GPIO (BCM) | Physical Pin | Wiring & Notes |
|---|---|---|---|
| **Power In** | `5 V` / `GND` | USB-C (or Pin 2/4 & 6) | From Buck #2 `OUT+` / `OUT−` (18 AWG + `1000 µF 10 V` cap) |
| **Wake Pad (`J2`)** | *(not on 40-pin)* | **`J2` square pad** | Below pins 35–40, left of 4-pin PoE header; reads `~5.0 V`. Connects to `2N2222A` Collector |
| **ESP32 UART** | `GPIO14` (TXD), `GPIO15` (RXD) | Pins 8, 10 | Via `1 kΩ` to ESP32 `GPIO16` / `GPIO17` (`/dev/serial0`, `115200` baud) |
| **Pi Alive (`gpio=24=op,dh`)** | `GPIO24` | Pin 18 | Via `1 kΩ` to ESP32 `GPIO23`; `HIGH` ~1–2 s into boot, drops `LOW` when `POWER_OFF_ON_HALT=1` shuts off `3.3 V` |
| **IMU (`BMI323`) & 8×8 ToF (`SEN0628`)** | `GPIO2` (SDA), `GPIO3` (SCL) | Pins 3, 5 + `3.3 V` (17), GND (9, 14) | Shared I2C1 bus (`0x69` IMU on chassis, `0x33` ToF on head, mode switch = I2C). Power both from **`3.3 V`** |
| **Head Servos (PWM)** | `GPIO13` (Pan), `GPIO12` (Tilt) | Pins 33, 32 | Yellow signal wires + **`10 kΩ` pull-downs** to GND. Red/Brown powered by **Buck #1**, never Pi! |
| **Servo Power Sense** | `GPIO4` | Pin 7 | Midpoint of **`10 kΩ`** (to Buck #1 `+5 V`) / **`20 kΩ`** (to `GND`) divider (`~3.33 V`). Freezes head when `LOW` |
| **2.42" SPI OLED (`SSD1309`)** | `GPIO8, 10, 11, 17, 25` | Pins 24(CS), 19(SDA/MOSI), 23(SCK), 11(RES), 22(DC) | Power from **`3.3 V` (pin 1)**, GND (pin 25). Board back resistor `R8` = SPI mode |
| **Passive Buzzer** | `GPIO26` | Pin 37 (via `100 Ω`), GND (39) | Piezo disc directly via `100 Ω`; magnetic coil (`16–40 Ω`) needs a `2N2222A` + `1N4148` flyback diode |
| **Optional Cooling Fan** | `GPIO22` | Pin 15 | Switch a 2-wire 5 V fan's `−` via a spare `2N2222A` (or 3-wire blue control pin) with `dtoverlay=gpio-fan,gpiopin=22,temp=55000` so fan stops when Pi halts |

---

## 5. Rebuild Software, Config & Boot Checklist

### 1. Pi OS & Repo Setup
```bash
git clone <your-repo-url> ~/Robot-RPi-Core && cd ~/Robot-RPi-Core
./install_pi.sh
```
Create `/etc/robot.env` (`chmod 640`, group `$USER`) with `GEMINI_API_KEY=...`, `VISION_SERVICE_BASE_URL=http://<mac>.local:8080`, and optional `BT_MAC=...`. See [README-SETUP.md](README-SETUP.md) for Bluetooth buds pairing.

### 2. Pi 4B Low-Power Halt & Boot Config (Required for `GLOBAL_EN`)
```bash
# Drop halted Pi 4B draw from ~350 mA to ~3 mA:
sudo rpi-eeprom-config --edit
# Set:
#   WAKE_ON_GPIO=0
#   POWER_OFF_ON_HALT=1
```
Verify `/boot/firmware/config.txt` includes (do **not** use `dtoverlay=gpio-poweroff`, which overrides `pm_power_off` and prevents `POWER_OFF_ON_HALT=1` from reaching ~3 mA):
```ini
dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
dtparam=audio=off
gpio=24=op,dh
# Optional fan control:
# dtoverlay=gpio-fan,gpiopin=22,temp=55000
```
Set `serial_port: "/dev/serial0"` in `ros2_ws/src/robot_bringup/config/robot.yaml` when switching from USB to UART2.

### 3. Flash ESP32 Drivetrain Firmware
```bash
# Stop robot first if flashing from the Pi:
sudo systemctl stop robot-voice
./flash.sh                           # or PORT=/dev/cu.usbserial-XXXX ./flash.sh from Mac
```
Hold the ESP32 `BOOT` button if upload stalls at `Connecting....`. Expected stamp: `drv8871-v11-esp32-pwr-vel-luna`.

### 4. Run, Rebuild & Service Commands
```bash
./start_robot.sh                     # auto (what systemd runs): reads the ESP32 toggle — Mode A = explore, then Pi poweroff;
                                     #   Mode B = voice + drivetrain; centre OFF = clean poweroff; no answer = retry, start nothing
./start_robot.sh command             # force Mode B: voice + drivetrain (manual foreground run)
./start_robot.sh explore             # force Mode A mapping + plant photos (no poweroff afterwards)
sudo systemctl status|restart|stop robot-voice
journalctl -u robot-voice -f
```
Rebuild ROS packages only after message/launch/dependency changes:
```bash
sudo systemctl stop robot-voice
cd ~/Robot-RPi-Core/ros2_ws && source /opt/ros/jazzy/setup.bash && source ../.venv/bin/activate
colcon build --symlink-install
sudo systemctl start robot-voice
```

---

## 6. Calibration & Verification Order

Always run from the Mac in `Monitoring-Service/` in this order after any wiring or mechanical rebuild:

```bash
cd ~/src/Monitoring-Service
python calibrate.py check       # I2C (69 IMU, 33 ToF), serial, servo sense, camera, OLED, buzzer
python calibrate.py encoders    # Lift robot, roll each track forward -> both MUST count UP on the right side
python calibrate_and_apply.py imu   # Ramp climb + roll + 90° turn -> verifies imu_axes & offsets
python calibrate.py tof         # Floor orientation & camera overlay
python calibrate.py tfluna      # Flat floor drop-guard baseline
python calibrate.py head        # pan_center_us, tilt_center_us, head_height_m
python calibrate.py drive       # ticks_per_cm, ticks_per_degree, velocity_pwm_per_mps, REVERSE_TRIM_PCT
```

### Motor ↔ Encoder Quick Fault Table
| Symptom | Cause |
|---|---|
| `F` drives straight, `R` turns left | Left/Right motor channels crossed |
| Sync error pinned constant on one side | Motor↔encoder pairing crossed (positive feedback) |
| Move hits `TIMEOUT`; one encoder counts down | A/B swapped **or** mirror motor missing `ENC_x_INVERT` (check wire colors first!) |
| `i2cdetect -y 1` missing `33` or `69` | Check `3.3 V`/GND, SDA/SCL swap, or ToF I2C slide switch (power-cycle after flipping) |

### Status OLED Error Codes
| Code | Meaning | Code | Meaning |
|---|---|---|---|
| `P01`/`P02` | Undervolt now / earlier (`<4.63 V`) | `G01`–`G08` | Head/servo fault (`G03` no power, `G07` latched → `python -m robot_core.sensors.gimbal reset`) |
| `P03`–`P05` | Throttled / freq capped / hot | `S01`–`S04` | ESP32 link / wheel stuck / e-stop / timeout |
| `B01` | Battery low | `N01`–`N03` | Drive stuck / unreachable / explore aborted |
| `V01`/`V02` | Mac vision unreachable / timeout | `C01`/`C02` | Camera open / capture error |
| `L01`–`L03` | Voice dropped / tool error | `A01` / `X01` | Audio / fatal error |

---

## 7. Critical Caveats (Do Not Skip!)

1. **ESP32 is `3.3 V`-only (NOT `5 V` tolerant):**
   * Power TSINY-8370 encoder `Blue (Vcc)` from **`3.3 V`** (its internal `10 kΩ` pull-up ties outputs to `Vcc`).
   * Pull TF-Luna I2C `SDA`/`SCL` up to **`3.3 V`** (never `5 V`).
   * Never wire an ESP32 GPIO straight to Pi `GLOBAL_EN` (`5 V` pull-up) — always go through the `2N2222A` open-collector transistor.
2. **Never use low-side N-MOSFET modules (e.g. `XY-MOS` / D4184) to switch Pi or Servo power:** They cut `GND` while leaving `+5 V`/`+11.1 V` live, causing current to leak backwards through UART/PWM signal pins and damaging GPIOs.
3. **Direct 3S LiPo on DRV8871:** Bulk capacitors on the motor rail MUST be rated **≥ 25 V** (never `10 V` on a `12.6 V` LiPo), and `velocity_pwm_per_mps` / `velocity_pwm_min` in `robot.yaml` must be re-tuned after moving from `8–9 V` to `11.1–12.6 V`.
4. **50C LiPo safety & standby draw:** Never run unattended Mode A schedules without the **`10 A` inline blade fuse** and a **≥ `15 A DC`** Kill Switch. After enabling `POWER_OFF_ON_HALT=1`, measure Buck #2 idle current with your USB camera plugged in — if the USB camera draws `>50 mA` while halted, upgrade Buck #2's `IN+` to a high-side P-MOSFET (`IRF4905`/`FQP27P06`). Always flip the Main Kill Switch **OFF** before unplugging XT60 or storing for multiple days.
5. **Never pulse `GLOBAL_EN` while Linux is running:** Pulling `GLOBAL_EN` low acts like yanking the power cord. Always send `$HALT` over UART and wait for `GPIO24` (`PI_ALIVE`) to drop `LOW` first.
6. **Head servo protection:** Keep `dtparam=audio=off` (Pi 3.5 mm audio shares PWM hardware with `GPIO12`/`GPIO13` and slams the head into stops), keep `10 kΩ` pull-downs on both yellow wires, and leave generous cable slack for `±90°` pan / `±45°` tilt.
7. **Keep the IMU rigidly mounted on the chassis:** Never mount the IMU on the pan/tilt gimbal (`imu_auto_tare: true` handles minor fixed base tilt; see [AGENTS.md](AGENTS.md)).
8. **Zero back-power on Pi UART:** Keep `1 kΩ` series resistors on `GPIO14/15/24`, and have the ESP32 set Pi-facing UART pins to high-Z (`INPUT`) whenever the Pi is halted.
9. **Right motor mirror-mount:** Right DRV8871 `IN1`/`IN2` are deliberately swapped in the harness (or swap motor `OUT1`/`OUT2` — never both), with `ENC_R_INVERT 1` in firmware.
10. **ROS `robot.yaml` deployment:** ROS 2 reads from `ros2_ws/install/.../robot.yaml` unless built with `--symlink-install`. After editing `robot.yaml`, confirm the installed copy updated and restart `robot-voice`.
