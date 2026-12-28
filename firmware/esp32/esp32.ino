/*
 * Robot ESP32 Firmware v11 — Drivetrain + Pi Power / Mode Controller
 *
 * Board   : ESP32 DevKit (ESP32-WROOM-32), Arduino-ESP32 core 3.x.
 *           3.3 V logic ONLY: NO pin is 5 V tolerant.
 * Drivers : 2x DRV8871 breakout (direct 3S LiPo 11.1 V nom, ILIM ~2.1 A via 30k)
 * Sensors : 2x TSINY-8370 quadrature Hall encoders (Vcc = 3.3 V)
 *           TF-Luna forward drop sensor on I2C (0x10, 4.7k pull-ups to 3.3 V)
 * Power   : 3-pin SPDT ON-OFF-ON mode switch (Mode A scheduled mapping / Center OFF / Mode B voice)
 *           2N2222A open-collector wake switch on Raspberry Pi 4B J2 GLOBAL_EN pad
 *           3S LiPo voltage divider on GPIO36 (VP) for OLED level & low-voltage cutoff
 *
 * ========================== PINOUT (AUTHORITATIVE) ==========================
 * Existing Drivetrain (unchanged from v10):
 *   GPIO25 (PWM) -> LEFT  DRV8871 IN1 (forward)
 *   GPIO26 (PWM) -> LEFT  DRV8871 IN2 (reverse)
 *   GPIO32 (PWM) -> RIGHT DRV8871 IN1 (forward — right board harness IN1/2 swapped)
 *   GPIO33 (PWM) -> RIGHT DRV8871 IN2 (reverse)
 *   GPIO18       <- LEFT  encoder A (yellow, INPUT_PULLUP, RISING int)
 *   GPIO34       <- LEFT  encoder B (white, input-only)
 *   GPIO19       <- RIGHT encoder A (yellow, INPUT_PULLUP, RISING int)
 *   GPIO35       <- RIGHT encoder B (white, input-only)
 *   GPIO21 / 22  <-> TF-Luna I2C SDA / SCL (4.7k pull-ups to 3.3 V; CFG -> GND)
 *
 * Pi 4B Power / Mode Link:
 *   GPIO27 (D27) -> [1k] -> 2N2222A Base (+ 10k to GND); Collector -> Pi J2 GLOBAL_EN, Emitter -> GND
 *   GPIO13       <- 3-pin SPDT Toggle Pin 1 (Mode A: Scheduled Room Mapping; INPUT_PULLUP + 100nF)
 *   GPIO14       <- 3-pin SPDT Toggle Pin 3 (Mode B: Always-On Voice;        INPUT_PULLUP + 100nF)
 *                   (Toggle center COM -> ESP32 GND; both HIGH = Center OFF)
 *   GPIO16 (RX2) <- [1k] <- Pi GPIO14 (pin 8,  TXD /dev/serial0, 115200 baud)
 *   GPIO17 (TX2) -> [1k] -> Pi GPIO15 (pin 10, RXD /dev/serial0, 115200 baud)
 *   GPIO23       <- [1k] <- Pi GPIO24 (pin 18, config.txt: gpio=24=op,dh; drops LOW when 3.3V halts) + 10k PD
 *   GPIO36 (VP)  <- VBAT_SW -> [100k] -> GPIO36 -> [27k] -> GND (+ 100nF)  (3S LiPo sense)
 *
 * Never use GPIO0, 2, 5, 12, 15 (boot straps) or GPIO6-11 (internal SPI flash).
 *
 * ================================ PROTOCOL ==================================
 * Every line, both directions (over BOTH USB Serial and UART2 GPIO16/17):
 *   $BODY*CS\n    (CS = two hex digits, XOR of every byte of BODY)
 *
 * Host -> ESP32:
 *   P                            heartbeat (feeds link watchdog)
 *   Q,<seq>                      ping                         -> A,<seq>
 *   V,<seq>,<pwm>                set open-loop speed 0-255    -> A,<seq>
 *   I,<seq>,<dir>                open-loop drive F/B/L/R      -> A,<seq>
 *   S,<seq>                      stop (active brake)          -> A,<seq> (+D if move active)
 *   M,<seq>,<dir>,<pwm>,<ticks>  encoder-counted move         -> A,<seq>, then D,<seq>,...
 *   T,<seq>,<pl>,<pr>            streamed wheel PWM -255..255 -> A,<seq>
 *   G,<seq>                      query mode & battery status  -> A,<seq> + H,<mode>,<mv>,<state>
 *   K,<seq>                      Mode A task done (pi halting)-> A,<seq>
 *
 * ESP32 -> Host:
 *   A,<seq>                      command accepted
 *   N,<seq>,<reason>             command rejected (BADARG | BUSY)
 *   D,<seq>,<status>,<el>,<er>   counted move done (OK | TIMEOUT | NOISE | STOP | LINK)
 *   E,<el>,<er>,<ol>,<or>,<ms>,<cm>  telemetry every 100 ms
 *   H,<mode>,<mv>,<state>        power/mode telemetry every 1000 ms (mode: A|B|O, mv: -1 if unfitted)
 *   W,<code>[,...]               warning: NOISE | MEMCORRUPT | RXBAD | LINK | VEL | HALT,<reason>
 *   B,<hex>,<build>              boot: reset-cause bits + build stamp
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

// Types placed before all functions so Arduino's auto-prototype generator sees them.
enum SwitchMode : uint8_t { SW_OFF = 0, SW_MODE_A = 1, SW_MODE_B = 2 };
enum PiState    : uint8_t { PI_OFF = 0, PI_BOOTING = 1, PI_RUNNING = 2, PI_HALTING = 3 };
#define RX_BODY_MAX 48
enum RxState { RX_IDLE, RX_BODY, RX_CS1, RX_CS2 };
struct RxParser {
  RxState state = RX_IDLE;
  char    body[RX_BODY_MAX + 1];
  uint8_t len = 0;
  uint8_t xor_acc = 0;
  uint8_t cs = 0;
};

// ---------------------------------------------------------------- //
// Reset cause mapped onto the AVR MCUSR bit meanings the host expects:
// 0x1 power-on / EN pin, 0x2 external, 0x4 brown-out, 0x8 WDT/crash.
// ---------------------------------------------------------------- //
uint8_t resetCause() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return 0x1;
    case ESP_RST_EXT:      return 0x2;
    case ESP_RST_BROWNOUT: return 0x4;
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return 0x8;
    default:               return 0x0;
  }
}

// Atomic encoder critical section (on ESP32 noInterrupts() is a no-op).
portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;
#undef noInterrupts
#undef interrupts
#define noInterrupts() portENTER_CRITICAL(&enc_mux)
#define interrupts()   portEXIT_CRITICAL(&enc_mux)

// -------------------------- Drivetrain Pins ---------------------- //
#define IN1_L    25  // Left  motor forward (PWM)
#define IN2_L    26  // Left  motor reverse (PWM)
#define IN1_R    32  // Right motor forward (PWM)
#define IN2_R    33  // Right motor reverse (PWM)
#define ENC_L    18  // Left  encoder channel A (interrupt)
#define ENC_R    19  // Right encoder channel A (interrupt)
#define ENC_L_B  34  // Left  encoder channel B (input-only)
#define ENC_R_B  35  // Right encoder channel B (input-only)

// Per-side quadrature polarity (forward hand-roll must count UP on both).
#define ENC_L_INVERT  0
#define ENC_R_INVERT  1   // right motor is mirror-mounted

// ---------------------- Power Manager Pins ----------------------- //
#define PIN_PI_WAKE    27  // D27 -> 1k -> 2N2222A Base -> Collector to Pi J2 GLOBAL_EN
#define PIN_SW_MODE_A  13  // 3-pin SPDT Pin 1 (LOW = Mode A Scheduled Mapping)
#define PIN_SW_MODE_B  14  // 3-pin SPDT Pin 3 (LOW = Mode B Always-On Voice)
#define PIN_PI_RX      16  // UART2 RX <- 1k <- Pi GPIO14 (TXD)
#define PIN_PI_TX      17  // UART2 TX -> 1k -> Pi GPIO15 (RXD)
#define PIN_PI_ALIVE   23  // <- 1k <- Pi GPIO24 (config.txt: gpio=24=op,dh; HIGH=running, LOW=3.3V halted)
#define PIN_VBAT_ADC   36  // VP (ADC1_CH0): 100k / 27k divider from VBAT_SW

// ------------------- Power / Mode Tunables ----------------------- //
// Light sleep when Pi is halted & motors stopped (preserves RAM, wakes on ANY toggle flip or timer).
#define ENABLE_LIGHT_SLEEP    1

// 3S LiPo divider: 100k top / 27k bottom -> ratio = (100 + 27) / 27 = 4.7037
#define VBAT_DIV_NUM          127UL
#define VBAT_DIV_DEN          27UL
#define VBAT_FITTED_MIN_MV    5000     // Below 5 V = divider not fitted on bench (ignore LVC)
#define VBAT_BOOT_MIN_MV      10500    // 3.50 V/cell: minimum voltage to boot the Pi
#define VBAT_LOW_HALT_MV      10200    // 3.40 V/cell: trigger graceful Pi shutdown
#define VBAT_LOW_HOLD_MS      5000UL   // Must stay below VBAT_LOW_HALT_MV this long

#define SW_DEBOUNCE_MS        80UL
#define WAKE_PULSE_MS         100UL    // 2N2222A pulse width on Pi GLOBAL_EN
#define PI_BOOT_TIMEOUT_MS    45000UL  // Max wait for Pi GPIO24 HIGH or UART frame after wake
#define PI_HALT_TIMEOUT_MS    35000UL  // Max wait for Pi GPIO24 LOW after sending $W,HALT
#define PI_HALT_GRACE_MS      1500UL   // Extra settle time after GPIO24 drops LOW
#define HALT_RESEND_MS        2000UL   // Re-send W,HALT while waiting for Pi shutdown
#define POWER_TELEM_MS        1000UL   // H frame cadence while Pi is running

// Mode A schedule: run periodic room mapping every 4 hours (override as needed).
#define MODE_A_INTERVAL_MS    (4UL * 3600UL * 1000UL)
#define MODE_A_MAX_RUN_MS     (65UL * 60UL * 1000UL)   // > robot.yaml max_minutes (60 min)
#define SLEEP_CHECK_US        (60ULL * 1000000ULL)     // Wake every 60 s in sleep to check VBAT/timer

// ---------------------- Drivetrain Tunables ---------------------- //
#define PWM_MAX            255
#define RAMP_STEP          3
#define RAMP_MS            6
#define BRAKE_MS_SAME      100
#define BRAKE_MS_REVERSE   250
#define MOVE_TIMEOUT_MS    15000UL
#define LINK_TIMEOUT_MS    1000UL
#define TELEMETRY_MS       100UL
#define LUNA_ADDR          0x10
#define LUNA_AMP_MIN       100
#define OPEN_LOOP_PWM      150
#define VEL_TIMEOUT_MS     300UL

#define SYNC_KP            0.4f
#define SYNC_DIFF_MAX      300
#define SYNC_AUTHORITY_PCT 20
#define SYNC_FLOOR_PCT     35
#define REVERSE_TRIM_PCT   7

#define MIN_PULSE_US       150UL
#define MAX_NOISE_STRIKES  5
#define ABSURD_COUNT       100000L

// ------------------------ Encoder State -------------------------- //
volatile long enc_left  = 0;
volatile long enc_right = 0;
volatile long odo_left  = 0;
volatile long odo_right = 0;
volatile int8_t enc_dir_l = 1;
volatile int8_t enc_dir_r = 1;
volatile unsigned long last_left_us  = 0;
volatile unsigned long last_right_us = 0;

static inline long labs32(long v) { return v < 0 ? -v : v; }

void IRAM_ATTR isr_left() {
  unsigned long now = micros();
  if (now - last_left_us < MIN_PULSE_US) return;
  last_left_us = now;
  int8_t step = digitalRead(ENC_L_B) ? -1 : 1;
#if ENC_L_INVERT
  step = -step;
#endif
  enc_left += step;
  odo_left += step;
}

void IRAM_ATTR isr_right() {
  unsigned long now = micros();
  if (now - last_right_us < MIN_PULSE_US) return;
  last_right_us = now;
  int8_t step = digitalRead(ENC_R_B) ? -1 : 1;
#if ENC_R_INVERT
  step = -step;
#endif
  enc_right += step;
  odo_right += step;
}

// ------------------------- Motion State -------------------------- //
int  target_pwm_left   = 0;
int  target_pwm_right  = 0;
int  current_pwm_left  = 0;
int  current_pwm_right = 0;

bool          move_active   = false;
long          target_ticks  = 0;
uint8_t       move_seq      = 0;
char          current_dir   = '\0';
unsigned long move_start_ms = 0;
uint8_t       noise_strikes = 0;

bool          brake_pending  = false;
unsigned long brake_until_ms = 0;
char          pending_dir    = '\0';
int           pending_speed  = 0;
long          pending_ticks  = 0;
uint8_t       pending_seq    = 0;

int           open_loop_speed = OPEN_LOOP_PWM;
bool          vel_active      = false;
unsigned long last_vel_ms     = 0;
unsigned long last_ramp_ms    = 0;
unsigned long last_rx_ms      = 0;

bool          stopping        = false;
unsigned int  pending_hold    = 0;

// -------------------- Power / Mode State ------------------------- //
SwitchMode    sw_mode              = SW_OFF;
SwitchMode    sw_raw_prev          = SW_OFF;
unsigned long sw_changed_ms        = 0;

PiState       pi_state             = PI_OFF;
unsigned long pi_state_since_ms    = 0;
unsigned long pi_halt_low_since_ms = 0;
unsigned long last_halt_send_ms    = 0;
const char*   halt_reason          = "SWITCH_OFF";
bool          pi_alive_seen_high   = false;
bool          sw_ever_engaged      = false;  // true once toggle enters A or B (bench-safe if unwired)
bool          user_halted_mode_b   = false;  // prevents auto-reboot after voice "shut down"
bool          mode_a_has_run       = false;
unsigned long mode_a_next_wake_ms  = 0;
unsigned long mode_a_run_start_ms  = 0;

int32_t       vbat_mv              = -1;     // -1 = divider not fitted
unsigned long low_bat_since_ms     = 0;
bool          uart2_enabled        = false;

static inline char modeChar(SwitchMode m) {
  if (m == SW_MODE_A) return 'A';
  if (m == SW_MODE_B) return 'B';
  return 'O';
}

static inline const char* piStateStr(PiState s) {
  switch (s) {
    case PI_BOOTING: return "BOOT";
    case PI_RUNNING: return "RUN";
    case PI_HALTING: return "HALT";
    default:         return "OFF";
  }
}

void softStop() {
  target_pwm_left  = 0;
  target_pwm_right = 0;
  stopping = true;
}

// --------------------- UART2 Back-Power Guard -------------------- //
// When Pi is halted, tri-state GPIO16/17 so ESP32 never feeds 3.3 V
// into an unpowered Pi GPIO through ESD clamp diodes.
void uart2Enable() {
  if (uart2_enabled) return;
  Serial2.begin(115200, SERIAL_8N1, PIN_PI_RX, PIN_PI_TX);
  uart2_enabled = true;
}

void uart2Disable() {
  if (!uart2_enabled) return;
  Serial2.flush();
  Serial2.end();
  pinMode(PIN_PI_RX, INPUT);
  pinMode(PIN_PI_TX, INPUT);
  uart2_enabled = false;
}

// --------------------------- TX Side ----------------------------- //
void writeFramedTo(Stream& s, const char* body, uint8_t cs) {
  s.print('$');
  s.print(body);
  s.print('*');
  if (cs < 0x10) s.print('0');
  s.println(cs, HEX);
}

void sendBody(const char* body) {
  uint8_t x = 0;
  for (const char* p = body; *p; ++p) x ^= (uint8_t)*p;
  writeFramedTo(Serial, body, x);
  if (uart2_enabled) writeFramedTo(Serial2, body, x);
}

void sendf(const char* fmt, ...) {
  char buf[80];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  sendBody(buf);
}

void sendPowerTelemetry() {
  sendf("H,%c,%ld,%s", modeChar(sw_mode), (long)vbat_mv, piStateStr(pi_state));
}

// ---------------------- ADC Voltage Sensing ---------------------- //
int32_t readDividerMv(uint8_t pin) {
  // Average 8 factory-calibrated millivolt readings to reject switching noise.
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += (uint32_t)analogReadMilliVolts(pin);
  uint32_t adc_mv = sum / 8;
  return (int32_t)((adc_mv * VBAT_DIV_NUM) / VBAT_DIV_DEN);
}

void samplePowerSensors() {
  int32_t mv = readDividerMv(PIN_VBAT_ADC);
  vbat_mv = (mv >= VBAT_FITTED_MIN_MV) ? mv : -1;
}

bool batteryCanBoot() {
  return (vbat_mv < 0) || (vbat_mv >= VBAT_BOOT_MIN_MV);
}

// ---------------------- Toggle Switch Input ---------------------- //
SwitchMode readSwitchRaw() {
  bool a_low = (digitalRead(PIN_SW_MODE_A) == LOW);
  bool b_low = (digitalRead(PIN_SW_MODE_B) == LOW);
  if (a_low && !b_low) return SW_MODE_A;
  if (b_low && !a_low) return SW_MODE_B;
  return SW_OFF;
}

void pollToggleSwitch(unsigned long now) {
  SwitchMode raw = readSwitchRaw();
  if (raw != sw_raw_prev) {
    sw_raw_prev = raw;
    sw_changed_ms = now;
  } else if (raw != sw_mode && (now - sw_changed_ms) >= SW_DEBOUNCE_MS) {
    SwitchMode prev = sw_mode;
    sw_mode = raw;
    if (sw_mode != SW_OFF) sw_ever_engaged = true;
    // Leaving Mode B clears the voice-shutdown latch so flipping back to B boots the Pi.
    if (prev == SW_MODE_B && sw_mode != SW_MODE_B) user_halted_mode_b = false;
    // Entering Mode A triggers an immediate mapping run if not already running.
    if (sw_mode == SW_MODE_A && prev != SW_MODE_A) {
      mode_a_has_run = false;
      mode_a_next_wake_ms = now;
    }
    if (pi_state == PI_RUNNING || pi_state == PI_BOOTING) sendPowerTelemetry();
  }
}

// --------------------- Pi Wake / Halt Control -------------------- //
void pulsePiWake() {
  // Open-collector 2N2222A pulse pulls Pi 4B GLOBAL_EN LOW for 100 ms.
  uart2Enable();
  digitalWrite(PIN_PI_WAKE, HIGH);
  delay(WAKE_PULSE_MS);
  digitalWrite(PIN_PI_WAKE, LOW);
  pi_state = PI_BOOTING;
  pi_state_since_ms = millis();
  pi_alive_seen_high = false;
  if (sw_mode == SW_MODE_A) {
    mode_a_has_run = true;
    mode_a_run_start_ms = pi_state_since_ms;
    mode_a_next_wake_ms = pi_state_since_ms + MODE_A_INTERVAL_MS;
  }
}

void finishMove(const char* status);

void beginPiHalt(const char* reason, unsigned long now) {
  if (pi_state == PI_OFF || pi_state == PI_HALTING) return;
  halt_reason = reason;
  brake_pending = false;
  vel_active = false;
  if (move_active) finishMove("STOP");
  else softStop();
  pi_state = PI_HALTING;
  pi_state_since_ms = now;
  pi_halt_low_since_ms = 0;
  last_halt_send_ms = now;
  sendf("W,HALT,%s", halt_reason);
  sendPowerTelemetry();
}

// ---------------------------- TF-Luna ---------------------------- //
bool luna_ok = false;
bool busIdle() { return true; }

bool pulledUp(uint8_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(10);
  pinMode(pin, INPUT);
  delayMicroseconds(20);
  return digitalRead(pin) == HIGH;
}

int readLuna() {
  if (!luna_ok || !busIdle()) return -1;
  Wire.beginTransmission(LUNA_ADDR);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom((uint8_t)LUNA_ADDR, (uint8_t)4) != 4) return -1;
  uint8_t b[4];
  for (uint8_t i = 0; i < 4; i++) b[i] = Wire.read();
  uint16_t dist = b[0] | ((uint16_t)b[1] << 8);
  uint16_t amp  = b[2] | ((uint16_t)b[3] << 8);
  if (amp < LUNA_AMP_MIN || amp == 0xFFFF) return -1;
  return (int)dist;
}

// ---------------------- Motor Primitives ------------------------- //
#define PIN_LOW(p)  analogWrite((p), 0)
#define PIN_HIGH(p) analogWrite((p), PWM_MAX)

void motorWrite(uint8_t in1, uint8_t in2, int pwm) {
  if (pwm == 0) {
    PIN_LOW(in1);
    PIN_LOW(in2);
  } else if (pwm > 0) {
    analogWrite(in1, min(pwm, PWM_MAX));
    PIN_LOW(in2);
  } else {
    PIN_LOW(in1);
    analogWrite(in2, min(-pwm, PWM_MAX));
  }
}

void coastMotors() {
  target_pwm_left = target_pwm_right = 0;
  current_pwm_left = current_pwm_right = 0;
  motorWrite(IN1_L, IN2_L, 0);
  motorWrite(IN1_R, IN2_R, 0);
}

void brakeMotors() {
  target_pwm_left = target_pwm_right = 0;
  current_pwm_left = current_pwm_right = 0;
  PIN_HIGH(IN1_L);
  PIN_HIGH(IN2_L);
  PIN_HIGH(IN1_R);
  PIN_HIGH(IN2_R);
}

// ------------------- Direction / Reversal Helpers ---------------- //
// NOTE: L and R are mirrored intentionally (left driver channel drives
// physical RIGHT wheel, paired consistently with enc_left).
void wheelSigns(char dir, int8_t &left, int8_t &right) {
  switch (dir) {
    case 'F': left =  1; right =  1; break;
    case 'B': left = -1; right = -1; break;
    case 'L': left =  1; right = -1; break;
    case 'R': left = -1; right =  1; break;
    default:  left =  0; right =  0; break;
  }
}

bool isReversal(char prev, char next) {
  int8_t pl, pr, nl, nr;
  wheelSigns(prev, pl, pr);
  wheelSigns(next, nl, nr);
  if (pl == 0 || nl == 0) return false;
  return (pl * nl < 0) || (pr * nr < 0);
}

// ------------------------ Move Lifecycle ------------------------- //
void beginDrive(char dir, int speed, long ticks, bool reset_counts) {
  stopping = false;
  coastMotors();
  current_dir = dir;

  int8_t ls, rs;
  wheelSigns(dir, ls, rs);
  noInterrupts();
  enc_dir_l = ls;
  enc_dir_r = rs;
  if (reset_counts) {
    enc_left  = 0;
    enc_right = 0;
    last_left_us  = 0;
    last_right_us = 0;
  }
  interrupts();

  target_ticks  = ticks;
  move_active   = (ticks > 0);
  move_start_ms = millis();
  noise_strikes = 0;

  target_pwm_left  = ls * speed;
  target_pwm_right = rs * speed;
  last_ramp_ms = millis();
}

void finishMove(const char* status) {
  move_active = false;
  softStop();
  long el, er;
  noInterrupts();
  el = enc_left;
  er = enc_right;
  interrupts();
  sendf("D,%u,%s,%ld,%ld", move_seq, status, el, er);
}

void armDrive(char dir, int speed, long ticks, uint8_t seq) {
  bool driving   = move_active || brake_pending ||
                   current_pwm_left != 0 || current_pwm_right != 0 ||
                   target_pwm_left != 0 || target_pwm_right != 0;
  bool reversing = isReversal(current_dir, dir);

  if (ticks == 0 && !reversing && driving && dir == current_dir &&
      !brake_pending && !move_active) {
    int8_t ls, rs;
    wheelSigns(dir, ls, rs);
    target_pwm_left  = ls * speed;
    target_pwm_right = rs * speed;
    move_seq = seq;
    return;
  }

  bool need_hold = reversing || (ticks > 0 && driving);
  if (need_hold) {
    softStop();
    pending_hold   = reversing ? BRAKE_MS_REVERSE : BRAKE_MS_SAME;
    brake_until_ms = 0;
    pending_dir    = dir;
    pending_speed  = speed;
    pending_ticks  = ticks;
    pending_seq    = seq;
    brake_pending  = true;
    move_active    = false;
  } else {
    move_seq = seq;
    beginDrive(dir, speed, ticks, ticks > 0);
  }
}

// --------------------------- RX Side ----------------------------- //
RxParser rx_usb;
RxParser rx_uart2;
uint16_t rx_bad = 0;
uint16_t rx_bad_reported = 0;

uint8_t  last_seq = 0xFF;
bool     have_last_reply = false;
char     last_reply[24];

void reply(uint8_t seq, const char* body) {
  strncpy(last_reply, body, sizeof(last_reply) - 1);
  last_reply[sizeof(last_reply) - 1] = '\0';
  last_seq = seq;
  have_last_reply = true;
  sendBody(body);
}

static int8_t hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void handleFrame(char* body) {
  // Receiving a valid frame proves a host is active even before GPIO23 (PI_ALIVE) is wired.
  if (pi_state == PI_BOOTING || pi_state == PI_OFF) {
    pi_state = PI_RUNNING;
    pi_state_since_ms = millis();
  }

  char kind = body[0];
  if (kind == 'P' && body[1] == '\0') return;

  unsigned int seq;
  char rbuf[24];

  if (kind == 'Q' || kind == 'S' || kind == 'G' || kind == 'K') {
    if (sscanf(body + 1, ",%u", &seq) != 1 || seq > 255) return;
    if (have_last_reply && (uint8_t)seq == last_seq) { sendBody(last_reply); return; }
    if (kind == 'S') {
      brake_pending = false;
      vel_active = false;
      if (move_active) finishMove("STOP");
      else softStop();
    }
    snprintf(rbuf, sizeof(rbuf), "A,%u", seq);
    reply(seq, rbuf);
    if (kind == 'G') {
      samplePowerSensors();
      sendPowerTelemetry();
    } else if (kind == 'K') {
      // Pi reports Mode A mapping complete and is running `systemctl poweroff`.
      pi_state = PI_HALTING;
      pi_state_since_ms = millis();
      pi_halt_low_since_ms = 0;
      halt_reason = "TASK_DONE";
      last_halt_send_ms = pi_state_since_ms;
    }
    return;
  }

  if (kind == 'V') {
    int v;
    if (sscanf(body + 1, ",%u,%d", &seq, &v) != 2 || seq > 255) return;
    if (have_last_reply && (uint8_t)seq == last_seq) { sendBody(last_reply); return; }
    v = constrain(v, 0, PWM_MAX);
    open_loop_speed = v;
    if (brake_pending && pending_ticks == 0) pending_speed = v;
    if (target_pwm_left  > 0) target_pwm_left  =  v;
    if (target_pwm_left  < 0) target_pwm_left  = -v;
    if (target_pwm_right > 0) target_pwm_right =  v;
    if (target_pwm_right < 0) target_pwm_right = -v;
    snprintf(rbuf, sizeof(rbuf), "A,%u", seq);
    reply(seq, rbuf);
    return;
  }

  if (kind == 'I') {
    char dir;
    if (sscanf(body + 1, ",%u,%c", &seq, &dir) != 2 || seq > 255) return;
    if (have_last_reply && (uint8_t)seq == last_seq) { sendBody(last_reply); return; }
    if (dir != 'F' && dir != 'B' && dir != 'L' && dir != 'R') {
      snprintf(rbuf, sizeof(rbuf), "N,%u,BADARG", seq);
      reply(seq, rbuf);
      return;
    }
    if (move_active) finishMove("STOP");
    vel_active = false;
    armDrive(dir, open_loop_speed, 0, (uint8_t)seq);
    snprintf(rbuf, sizeof(rbuf), "A,%u", seq);
    reply(seq, rbuf);
    return;
  }

  if (kind == 'T') {
    int pl, pr;
    if (sscanf(body + 1, ",%u,%d,%d", &seq, &pl, &pr) != 3 || seq > 255) return;
    if (have_last_reply && (uint8_t)seq == last_seq) { sendBody(last_reply); return; }
    if (move_active || (brake_pending && pending_ticks > 0)) {
      snprintf(rbuf, sizeof(rbuf), "N,%u,BUSY", seq);
      reply(seq, rbuf);
      return;
    }
    pl = constrain(pl, -PWM_MAX, PWM_MAX);
    pr = constrain(pr, -PWM_MAX, PWM_MAX);
    brake_pending = false;
    if (pl == 0 && pr == 0) {
      vel_active = false;
      softStop();
    } else {
      stopping = false;
      vel_active = true;
      last_vel_ms = millis();
      current_dir = 'T';
      noInterrupts();
      enc_dir_l = (pr >= 0) ? 1 : -1;
      enc_dir_r = (pl >= 0) ? 1 : -1;
      interrupts();
      target_pwm_left  = pr;
      target_pwm_right = pl;
    }
    snprintf(rbuf, sizeof(rbuf), "A,%u", seq);
    reply(seq, rbuf);
    return;
  }

  if (kind == 'M') {
    char dir;
    int speed;
    long ticks;
    if (sscanf(body + 1, ",%u,%c,%d,%ld", &seq, &dir, &speed, &ticks) != 4 ||
        seq > 255) return;
    if (have_last_reply && (uint8_t)seq == last_seq) { sendBody(last_reply); return; }
    if ((dir != 'F' && dir != 'B' && dir != 'L' && dir != 'R') ||
        speed <= 0 || speed > PWM_MAX || ticks <= 0) {
      snprintf(rbuf, sizeof(rbuf), "N,%u,BADARG", seq);
      reply(seq, rbuf);
      return;
    }
    if (move_active || (brake_pending && pending_ticks > 0)) {
      snprintf(rbuf, sizeof(rbuf), "N,%u,BUSY", seq);
      reply(seq, rbuf);
      return;
    }
    vel_active = false;
    armDrive(dir, speed, ticks, (uint8_t)seq);
    snprintf(rbuf, sizeof(rbuf), "A,%u", seq);
    reply(seq, rbuf);
    return;
  }
}

void pollStream(Stream& s, RxParser& rx) {
  while (s.available()) {
    char c = s.read();
    if (c == '$') {
      rx.state = RX_BODY;
      rx.len = 0;
      rx.xor_acc = 0;
      continue;
    }
    switch (rx.state) {
      case RX_IDLE:
        break;
      case RX_BODY:
        if (c == '*') {
          rx.state = RX_CS1;
        } else if (c == '\r' || c == '\n') {
          rx.state = RX_IDLE;
          rx_bad++;
        } else if (rx.len < RX_BODY_MAX) {
          rx.body[rx.len++] = c;
          rx.xor_acc ^= (uint8_t)c;
        } else {
          rx.state = RX_IDLE;
          rx_bad++;
        }
        break;
      case RX_CS1: {
        int8_t v = hexVal(c);
        if (v < 0) { rx.state = RX_IDLE; rx_bad++; }
        else       { rx.cs = (uint8_t)v << 4; rx.state = RX_CS2; }
        break;
      }
      case RX_CS2: {
        int8_t v = hexVal(c);
        rx.state = RX_IDLE;
        if (v < 0) { rx_bad++; break; }
        if ((uint8_t)(rx.cs | v) == rx.xor_acc) {
          rx.body[rx.len] = '\0';
          last_rx_ms = millis();
          handleFrame(rx.body);
        } else {
          rx_bad++;
        }
        break;
      }
    }
  }
}

void pollSerial() {
  pollStream(Serial, rx_usb);
  if (uart2_enabled) pollStream(Serial2, rx_uart2);
}

// ---------------- Power / Toggle State Machine ------------------- //
void enterStandbyLightSleep() {
#if ENABLE_LIGHT_SLEEP
  coastMotors();            // DRV8871 auto-sleeps (<10 uA) when IN1=IN2=LOW
  uart2Disable();           // High-Z GPIO16/17 so zero back-power into halted Pi
  Serial.flush();

  // Wake immediately on ANY toggle switch flip OR if the Pi powers on / reboots (GPIO24 -> GPIO23 HIGH).
  gpio_wakeup_enable((gpio_num_t)PIN_SW_MODE_A,
                     digitalRead(PIN_SW_MODE_A) == LOW ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL);
  gpio_wakeup_enable((gpio_num_t)PIN_SW_MODE_B,
                     digitalRead(PIN_SW_MODE_B) == LOW ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL);
  gpio_wakeup_enable((gpio_num_t)PIN_PI_ALIVE, GPIO_INTR_HIGH_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  esp_sleep_enable_timer_wakeup(SLEEP_CHECK_US);

  esp_light_sleep_start();

  gpio_wakeup_disable((gpio_num_t)PIN_SW_MODE_A);
  gpio_wakeup_disable((gpio_num_t)PIN_SW_MODE_B);
  gpio_wakeup_disable((gpio_num_t)PIN_PI_ALIVE);
#endif
}

void servicePowerManager(unsigned long now) {
  static unsigned long last_pwr_sample = 0;
  if (now - last_pwr_sample >= POWER_TELEM_MS) {
    last_pwr_sample = now;
    samplePowerSensors();
    if (pi_state == PI_RUNNING || pi_state == PI_HALTING) {
      sendPowerTelemetry();
    }
  }

  bool pi_alive = (digitalRead(PIN_PI_ALIVE) == HIGH);

  // Low-battery sustained check (only when VBAT divider is fitted).
  bool low_bat_trip = false;
  if (vbat_mv >= 0 && vbat_mv < VBAT_LOW_HALT_MV) {
    if (low_bat_since_ms == 0) low_bat_since_ms = now;
    if (now - low_bat_since_ms >= VBAT_LOW_HOLD_MS) low_bat_trip = true;
  } else {
    low_bat_since_ms = 0;
  }

  switch (pi_state) {
    case PI_OFF: {
      if (pi_alive) {
        // Pi powered on or rebooted externally — enable UART2 immediately.
        uart2Enable();
        pi_state = PI_RUNNING;
        pi_state_since_ms = now;
        pi_alive_seen_high = true;
        user_halted_mode_b = false;
        break;
      }

      bool want_boot = false;
      if (!low_bat_trip && batteryCanBoot()) {
        if (sw_mode == SW_MODE_B && !user_halted_mode_b) {
          want_boot = true;
        } else if (sw_mode == SW_MODE_A) {
          if (!mode_a_has_run || (long)(now - mode_a_next_wake_ms) >= 0) {
            want_boot = true;
          }
        }
      }

      if (want_boot) {
        pulsePiWake();
      } else {
        // Stay awake while a switch debounce is pending or a USB debug host is talking.
        bool motors_idle = !move_active && !brake_pending && !stopping &&
                           current_pwm_left == 0 && current_pwm_right == 0;
        if (motors_idle && sw_raw_prev == sw_mode &&
            (now - pi_state_since_ms) > 1500UL && (now - last_rx_ms) > 2000UL) {
          enterStandbyLightSleep();
        }
      }
      break;
    }

    case PI_BOOTING:
      if (pi_alive) {
        pi_alive_seen_high = true;
        pi_state = PI_RUNNING;
        pi_state_since_ms = now;
      } else if (now - pi_state_since_ms >= PI_BOOT_TIMEOUT_MS) {
        // Boot timed out (missing GPIO24 wire/config or slow boot). Latch Mode B
        // halted so we NEVER loop and hard-cut a running Pi via GLOBAL_EN every 45 s;
        // cycle toggle OFF -> B to retry.
        uart2Disable();
        if (sw_mode == SW_MODE_B) user_halted_mode_b = true;
        pi_state = PI_OFF;
        pi_state_since_ms = now;
      }
      break;

    case PI_RUNNING:
      if (pi_alive) {
        pi_alive_seen_high = true;
      } else if (pi_alive_seen_high) {
        // Pi powered itself off cleanly (e.g., voice "shut down" or Mode A finished).
        delay(PI_HALT_GRACE_MS);
        coastMotors();
        uart2Disable();
        if (sw_mode == SW_MODE_B) user_halted_mode_b = true;
        pi_state = PI_OFF;
        pi_state_since_ms = now;
        break;
      }

      if (low_bat_trip) {
        beginPiHalt("LOW_BAT", now);
      } else if (sw_mode == SW_OFF && (pi_alive_seen_high || sw_ever_engaged)) {
        beginPiHalt("SWITCH_OFF", now);
      } else if (sw_mode == SW_MODE_A && (now - mode_a_run_start_ms) >= MODE_A_MAX_RUN_MS) {
        beginPiHalt("MODE_A_TIMEOUT", now);
      }
      break;

    case PI_HALTING:
      if (!pi_alive) {
        if (pi_halt_low_since_ms == 0) pi_halt_low_since_ms = now;
        if (now - pi_halt_low_since_ms >= PI_HALT_GRACE_MS) {
          coastMotors();
          uart2Disable();
          pi_state = PI_OFF;
          pi_state_since_ms = now;
          pi_halt_low_since_ms = 0;
        }
      } else {
        pi_halt_low_since_ms = 0;
        if (now - pi_state_since_ms >= PI_HALT_TIMEOUT_MS) {
          // Safety fallback if Linux hung during shutdown.
          coastMotors();
          uart2Disable();
          pi_state = PI_OFF;
          pi_state_since_ms = now;
        } else if (now - last_halt_send_ms >= HALT_RESEND_MS) {
          last_halt_send_ms = now;
          sendf("W,HALT,%s", halt_reason);
        }
      }
      break;
  }
}

// ---------------------------- Setup ------------------------------ //
void setup() {
  uint8_t cause = resetCause();

  // Hold Pi wake pin LOW immediately so 2N2222A never glitches GLOBAL_EN on boot.
  pinMode(PIN_PI_WAKE, OUTPUT);
  digitalWrite(PIN_PI_WAKE, LOW);

  pinMode(PIN_SW_MODE_A, INPUT_PULLUP);
  pinMode(PIN_SW_MODE_B, INPUT_PULLUP);
  pinMode(PIN_PI_ALIVE,  INPUT);      // external 10k pull-down
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);     // ~0.1–2.8 V linear range for 100k/27k divider

  Serial.begin(115200);

  pinMode(IN1_L, OUTPUT);
  pinMode(IN2_L, OUTPUT);
  pinMode(IN1_R, OUTPUT);
  pinMode(IN2_R, OUTPUT);
  pinMode(ENC_L,   INPUT_PULLUP);
  pinMode(ENC_R,   INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isr_left,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isr_right, RISING);

  coastMotors();

  // Sample initial switch & Pi state before enabling UART2.
  sw_mode = sw_raw_prev = readSwitchRaw();
  if (sw_mode != SW_OFF) sw_ever_engaged = true;
  sw_changed_ms = millis();
  samplePowerSensors();
  if (digitalRead(PIN_PI_ALIVE) == HIGH) {
    uart2Enable();
    pi_state = PI_RUNNING;
    pi_alive_seen_high = true;
  } else {
    pinMode(PIN_PI_RX, INPUT);
    pinMode(PIN_PI_TX, INPUT);
    pi_state = PI_OFF;
  }
  pi_state_since_ms = millis();

  bool luna_bus = pulledUp(SDA) && pulledUp(SCL);
  Wire.begin();
  Wire.setTimeOut(5);
  delay(200);
  if (luna_bus && busIdle()) {
    Wire.beginTransmission(LUNA_ADDR);
    luna_ok = (Wire.endTransmission() == 0);
  }

  sendf(luna_ok ? "B,%X,drv8871-v11-esp32-pwr-vel-luna built " __DATE__ " " __TIME__
                : "B,%X,drv8871-v11-esp32-pwr-vel-noluna built " __DATE__ " " __TIME__, cause);
  sendPowerTelemetry();
  last_rx_ms = millis();
}

// ----------------------------- Loop ------------------------------ //
void loop() {
  unsigned long now = millis();

  pollToggleSwitch(now);
  pollSerial();
  servicePowerManager(now);

  now = millis();

  // ---- Link watchdog: never drive without a live host ------------ //
  bool driving = move_active || brake_pending ||
                 current_pwm_left != 0 || current_pwm_right != 0 ||
                 target_pwm_left != 0 || target_pwm_right != 0;
  if (driving && !stopping && (now - last_rx_ms) > LINK_TIMEOUT_MS) {
    brake_pending = false;
    if (move_active) finishMove("LINK");
    else softStop();
    sendBody("W,LINK");
  }

  // ---- Velocity watchdog ----------------------------------------- //
  if (vel_active && (now - last_vel_ms) > VEL_TIMEOUT_MS) {
    vel_active = false;
    softStop();
    sendBody("W,VEL");
  }

  // ---- Brake dead-time expiry ------------------------------------ //
  if (brake_pending && brake_until_ms != 0 &&
      (long)(now - brake_until_ms) >= 0) {
    brake_pending = false;
    move_seq = pending_seq;
    if (pending_ticks > 0) {
      beginDrive(pending_dir, pending_speed, pending_ticks, true);
    } else {
      open_loop_speed = pending_speed;
      beginDrive(pending_dir, pending_speed, 0, false);
    }
  }

  // ---- PWM ramp + bounded sync trim ------------------------------ //
  if (now - last_ramp_ms >= RAMP_MS) {
    last_ramp_ms = now;

    int tl = target_pwm_left;
    int tr = target_pwm_right;

    if (move_active && tl != 0 && tr != 0) {
      long el, er;
      noInterrupts();
      el = enc_left;
      er = enc_right;
      interrupts();

      long pl = el * (long)enc_dir_l;
      long pr = er * (long)enc_dir_r;

      long diff = pl - pr;
      if (diff >  SYNC_DIFF_MAX) diff =  SYNC_DIFF_MAX;
      if (diff < -SYNC_DIFF_MAX) diff = -SYNC_DIFF_MAX;

      int base = (target_pwm_left < 0) ? -target_pwm_left : target_pwm_left;
      int lim  = (int)((long)base * SYNC_AUTHORITY_PCT / 100);
      int corr = (int)(SYNC_KP * (float)diff);
      if (corr >  lim) corr =  lim;
      if (corr < -lim) corr = -lim;

      int floor_pwm = (int)((long)base * SYNC_FLOOR_PCT / 100);
      int mag_l = base - corr;
      int mag_r = base + corr;
      if (target_pwm_left  < 0) mag_l = (int)((long)mag_l * (100 + REVERSE_TRIM_PCT) / 100);
      if (target_pwm_right < 0) mag_r = (int)((long)mag_r * (100 + REVERSE_TRIM_PCT) / 100);
      if (mag_l < floor_pwm) mag_l = floor_pwm;
      if (mag_r < floor_pwm) mag_r = floor_pwm;
      if (mag_l > PWM_MAX)   mag_l = PWM_MAX;
      if (mag_r > PWM_MAX)   mag_r = PWM_MAX;

      tl = (target_pwm_left  < 0) ? -mag_l : mag_l;
      tr = (target_pwm_right < 0) ? -mag_r : mag_r;
    }

    int step = stopping ? (RAMP_STEP * 2) : RAMP_STEP;
    int step_l = current_pwm_left;
    int step_r = current_pwm_right;
    if      (step_l < tl) step_l = min(step_l + step, tl);
    else if (step_l > tl) step_l = max(step_l - step, tl);
    if      (step_r < tr) step_r = min(step_r + step, tr);
    else if (step_r > tr) step_r = max(step_r - step, tr);

    bool changed = (step_l != current_pwm_left) || (step_r != current_pwm_right);
    current_pwm_left  = step_l;
    current_pwm_right = step_r;

    if (changed || current_pwm_left != 0 || current_pwm_right != 0) {
      motorWrite(IN1_L, IN2_L, current_pwm_left);
      motorWrite(IN1_R, IN2_R, current_pwm_right);
    }

    if (stopping && current_pwm_left == 0 && current_pwm_right == 0) {
      stopping = false;
      brakeMotors();
      if (brake_pending) brake_until_ms = millis() + pending_hold;
    }
  }

  // ---- Move completion / timeout / encoder sanity ---------------- //
  if (move_active) {
    long el, er;
    noInterrupts();
    el = enc_left;
    er = enc_right;
    interrupts();

    long pl = el * (long)enc_dir_l;
    long pr = er * (long)enc_dir_r;
    if (pl < 0) pl = 0;
    if (pr < 0) pr = 0;

    bool runaway = false;
    if (pl > 50 && pr > 50) {
      if (pl > 10 * pr || pr > 10 * pl) runaway = true;
    } else if (pl > 10000 && pr < 10) {
      runaway = true;
    } else if (pr > 10000 && pl < 10) {
      runaway = true;
    }

    if (runaway) {
      bool absurd = labs32(el) > ABSURD_COUNT || labs32(er) > ABSURD_COUNT;
      if (!absurd) noise_strikes++;
      if (noise_strikes > MAX_NOISE_STRIKES) {
        finishMove("NOISE");
      } else {
        long good = (pl < pr) ? pl : pr;
        int8_t ls, rs;
        wheelSigns(current_dir, ls, rs);
        noInterrupts();
        enc_dir_l = ls;
        enc_dir_r = rs;
        if (pl > pr) enc_left  = good * (long)ls;
        else         enc_right = good * (long)rs;
        interrupts();
        sendf(absurd ? "W,MEMCORRUPT,%ld,%ld" : "W,NOISE,%ld,%ld", el, er);
      }
    } else if (pl >= target_ticks && pr >= target_ticks) {
      finishMove("OK");
    } else if (now - move_start_ms > MOVE_TIMEOUT_MS) {
      finishMove("TIMEOUT");
    }
  }

  // ---- Telemetry (100 ms while Pi is active or USB host present) -- //
  static unsigned long last_telem = 0;
  if (now - last_telem >= TELEMETRY_MS) {
    last_telem = now;
    long el, er, ol, orr;
    noInterrupts();
    el = enc_left;
    er = enc_right;
    ol = odo_left;
    orr = odo_right;
    interrupts();
    sendf("E,%ld,%ld,%ld,%ld,%lu,%d", el, er, ol, orr, now, readLuna());
  }

  // ---- Corrupt-frame counter (rate-limited) ----------------------- //
  static unsigned long last_rxbad = 0;
  if (rx_bad != rx_bad_reported && now - last_rxbad >= 5000) {
    last_rxbad = now;
    rx_bad_reported = rx_bad;
    sendf("W,RXBAD,%u", rx_bad);
  }
}
