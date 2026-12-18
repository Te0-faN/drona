// =====================================================================
//  ESP32 QUADCOPTER - flight code for a 4-in-1 AM32 ESC (DShot300)
//  Version 1.3
//    1.1  adds IMU_MOUNT: sensor axis remap
//    1.2  angle filter now handles yaw while tilted (Euler-rate fix),
//         new safety stop when the drone spins faster than
//         YAW_RATE_LIMIT, staged power / tuning notes in the comments.
//    1.3  calibration split in two (section 4):
//           LEVEL: measured ONCE on a level surface and saved in flash
//                  (phone LEVEL button, or Serial key c).
//           GYRO:  measured automatically whenever the drone sits still
//                  while disarmed. Power-on needs no level surface.
//         Arming needs a saved level calibration and a gyro calibration
//         from the last 3 s.
//         Logging (section 10): time-stamped events, a summary after
//         every flight, and a flight recorder (the last 20 s of flight,
//         50 samples per second) at http://192.168.4.1/log or with the
//         Serial key d.
//         Gains, power caps, pins and motor mixing are UNCHANGED.
//  Props out: all motor directions reversed, yaw signs in the mixer flipped.
// =====================================================================
//
//  !!!  PROPELLERS OFF for every bench test.  !!!
//
//  Hardware this is written for:
//    - ESP32 dev board (classic ESP32, WROOM-32 module), Arduino IDE.
//      Written for the ESP32 Arduino core 2.x and 3.x.
//    - MPU-6500 module: SDA = GPIO21, SCL = GPIO22, VCC = 3V3.
//      (An MPU-6050 or MPU-9250 also works: the code accepts their IDs.)
//      Mounted chip side UP. If the printed X arrow does NOT point to the
//      FRONT, set IMU_MOUNT below (section F).
//    - FlyingRC 4-in-1 AM32 45A ESC, driven with DShot300:
//        M1 -> GPIO25 (rear-left,   CW)     M2 -> GPIO27 (front-left,  CCW)
//        M3 -> GPIO26 (rear-right,  CCW)    M4 -> GPIO13 (front-right, CW)
//        ESC G  -> ESP32 GND
//        ESC VBAT, CURR, TX -> NOT connected (VBAT = battery voltage!)
//    - 4x 1504 3600KV motors, 3 inch props, 3S LiPo.
//    - Phone control over the ESP32's own Wi-Fi.
//
//  Needs ONE extra library: "WebSockets" by Markus Sattler
//    Arduino IDE: Tools -> Manage Libraries... -> search "WebSockets".
//  No MPU library is needed: the sensor is read directly.
//
//  Motor layout, seen from above ("props out"):
//
//                 FRONT
//        M2 (CCW)           M4 (CW)
//
//        M1 (CW)            M3 (CCW)
//                 BACK
//  Diagonal motors spin the same way:
//    M1 and M4 clockwise, M2 and M3 counter-clockwise.
//
//  Serial Monitor (115200 baud). Type a key, then press Enter:
//    k        STOP everything
//    1 2 3 4  bench test: spin ONE motor for 3 s   (PROPELLERS OFF!)
//    a        bench test: spin ALL motors for 3 s  (PROPELLERS OFF!)
//    + / -    bench test speed up / down
//    c        level calibration (drone on a LEVEL surface, still)
//    i        info: calibration, errors, last flights
//    d        print the flight log (CSV)
//    p        printing on / off
//    h        help
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>   // library "WebSockets" by Markus Sattler
#include <Preferences.h>        // flash storage for the level calibration (built in)
#include <esp_arduino_version.h>
#include <esp_system.h>         // esp_reset_reason()
#include <math.h>
#include <stdarg.h>
#include <string.h>

#ifndef ESP_ARDUINO_VERSION_MAJOR
#error "ESP32 Arduino core too old. Install version 2.x or 3.x in the Boards Manager."
#endif

// #####################################################################
// ##                                                                 ##
// ##   SETTINGS YOU MAY CHANGE                                       ##
// ##   (the guide has a table that explains every one of them)       ##
// ##                                                                 ##
// #####################################################################

// ---------------------------------------------------------------------
// A. MOTOR SIGNAL (DShot numbers)
// ---------------------------------------------------------------------
// What the ESC understands:
//   0           = motor STOPPED.  This is the "motors off" value.
//   1 ... 47    = special commands. This code NEVER sends them.
//   48 ... 2047 = throttle. 48 = slowest, 2047 = full power.
constexpr uint16_t DSHOT_STOP = 0;
constexpr uint16_t DSHOT_MIN_THROTTLE = 48;
constexpr uint16_t DSHOT_MAX_THROTTLE = 2047;

// Slowest speed while flying ("idle"). Every motor command starts here.
// MEASURE IT (test plan, step 9): the highest start-up value of the
// 4 motors + 20.  120 is only a guess until you measure.
constexpr uint16_t MOTOR_IDLE_DSHOT = 60;

// ---------------------------------------------------------------------
// B. THROTTLE LIMITS (in % of the motor range ABOVE idle)
// ---------------------------------------------------------------------
//   0 %   = idle (MOTOR_IDLE_DSHOT)
//   100 % = full power (DShot 2047)
//
// THROTTLE_CAP_PCT: the phone throttle at 100 % gives this much.
// MOTOR_MAX_PCT:    no motor may EVER go above this, even with the
//                   balance corrections added on top. Hard cap.
//
//   (the values set below, 60 and 75, are stage 3 values)
//   Stage 1, bench, PROPELLERS OFF:  25 and 35
//   Stage 2, tethered, props on:     40 and 55, then raise in steps
//   Stage 3, free flight:            65 and 75 was the value tested in a
//            simulation. A 3S drone of about 280 g probably needs 45-60 %
//            to hover (4S: less). MEASURE the thrust of one motor on a
//            scale before you trust this.
//   (the guide explains every stage)
constexpr float THROTTLE_CAP_PCT = 60.0f;
constexpr float MOTOR_MAX_PCT = 75.0f;

// How fast the throttle may follow the stick (% per second).
constexpr float THROTTLE_RAMP_UP_PCT_S = 50.0f;
constexpr float THROTTLE_RAMP_DOWN_PCT_S = 100.0f;

// #####################################################################
// ##                                                                 ##
// ##   C. PID CONSTANTS  -  THIS IS WHERE YOU TUNE                   ##
// ##                                                                 ##
// #####################################################################
// The PID output is in "% of the motor range".
//   KP: % per degree of tilt error            (the "spring")
//   KI: % per degree-second of error that stays (fixes a steady lean)
//   KD: % per degree/second of tilting speed  (the "brake")
//
// These are NOT your old gains. The old ones were for a 0-255
// brushed-motor scale: 2.0 per degree there = 0.78 % per degree,
// about 8 times stronger than the starting values below.
// Change ONE value at a time (tuning steps are in the guide).
//
// Tuning steps tested in a simulation (do them on the TETHER, one
// at a time, and go back if the motors buzz, get hot or oscillate):
//   step 1:  KP 0.10 -> 0.20  and  KD 0.015 -> 0.030  (roll AND pitch)
//   step 2:  KI 0.00 -> 0.10  (roll AND pitch) - removes a steady lean
//            caused by an off-centre battery. KI only works above
//            I_ACTIVE_THROTTLE_PCT.
// The values below already include steps 1 and 2. They are still slow:
// the drone corrects a tilt in about 1-2 seconds.
constexpr float ROLL_KP = 0.20f;
constexpr float ROLL_KI = 0.10f;
constexpr float ROLL_KD = 0.030f;

constexpr float PITCH_KP = 0.20f;
constexpr float PITCH_KI = 0.10f;
constexpr float PITCH_KD = 0.030f;

// Yaw holds the turning speed you ask for.
//   YAW_KP: % per degree/second of turning-speed error
//   YAW_KI: removes a slow, steady spin (start at 0)
//           Set to 0.02: the tethered flight log showed a steady left
//           turn of 20-60 deg/s that the P part alone cannot remove.
//           If the drone starts to swing left and right in yaw, go back to 0.01.
constexpr float YAW_KP = 0.05f;
constexpr float YAW_KI = 0.02f;

constexpr float MAX_CORRECTION_PCT = 15.0f;      // biggest roll / pitch push
constexpr float MAX_YAW_CORRECTION_PCT = 10.0f;  // biggest yaw push
constexpr float I_LIMIT_PCT = 5.0f;              // biggest push the I part may add
constexpr float I_ACTIVE_THROTTLE_PCT = 30.0f;   // I builds up only above this throttle

// If the WRONG motors speed up in the tilt test, change a sign to -1.
// With IMU_MOUNT set correctly, all three should stay +1.
constexpr float ROLL_SIGN = 1.0f;
constexpr float PITCH_SIGN = 1.0f;
constexpr float YAW_SIGN = 1.0f;

// ---------------------------------------------------------------------
// D. PHONE CONTROL
// ---------------------------------------------------------------------
const char *const WIFI_NAME = "DRONE";
const char *const WIFI_PASSWORD = "drone1234";   // CHANGE THIS (8+ characters)

constexpr float MAX_TILT_COMMAND = 10.0f;   // right stick at the edge = this many degrees
constexpr float YAW_RATE_MAX = 90.0f;       // left stick at the side = this many degrees/second

// ---------------------------------------------------------------------
// E. SAFETY
// ---------------------------------------------------------------------
constexpr uint32_t COMMAND_TIMEOUT_MS = 500;  // no phone message this long -> motors off
constexpr float TILT_LIMIT = 45.0f;           // tilted more than this -> motors off
constexpr float YAW_RATE_LIMIT = 400.0f;      // spinning faster than this (deg/s) -> motors off
                                              // (a wrong prop direction or YAW_SIGN makes the
                                              //  yaw loop run away; the sensor reads up to 500)
constexpr float ARM_MAX_TILT = 10.0f;         // must be this level to arm
constexpr uint32_t SENSOR_STALE_MS = 20;      // no NEW sensor data this long -> motors off
constexpr uint32_t SENSOR_FROZEN_MS = 100;    // sensor numbers identical this long -> motors off
constexpr uint32_t ESC_STARTUP_MS = 3000;     // send "stop" this long before arming is allowed

// ---------------------------------------------------------------------
// F. LOOP, SENSOR AND FILTER
// ---------------------------------------------------------------------
constexpr uint32_t LOOP_INTERVAL_US = 2000;   // 2000 us = 500 times per second

// Which way does the chip's printed X arrow point? (chip side UP)
//   0 = FRONT (normal)   1 = LEFT   2 = RIGHT   3 = REAR
// Set it from the tilt test:
//   Lift the front edge -> Roll changes (not Pitch) and lift the left
//   side -> Pitch changes (not Roll):
//     Roll goes NEGATIVE when front is lifted  -> arrow points LEFT  -> 1
//     Roll goes POSITIVE when front is lifted  -> arrow points RIGHT -> 2
// After the fix, with the signs at +1:
//   front edge up  -> Pitch NEGATIVE, Roll near 0
//   left side up   -> Roll  POSITIVE, Pitch near 0
// If both angles move correctly but both signs are reversed, you chose
// the wrong side: swap 1 and 2 (do NOT touch ROLL_SIGN / PITCH_SIGN).
constexpr int IMU_MOUNT = 2;   // <-- set from your tilt test
static_assert(IMU_MOUNT >= 0 && IMU_MOUNT <= 3, "IMU_MOUNT must be 0, 1, 2 or 3");

// How many seconds the accelerometer takes to pull the angle back.
// 0.8 s means the same as "alpha = 0.9975" at 500 Hz.
constexpr float FILTER_TAU_S = 0.8f;
// The same while DISARMED. Shorter, so the angle is correct about 1 s
// after the drone is put down. Not used in flight.
constexpr float FILTER_TAU_DISARMED_S = 0.2f;

// Only trust the accelerometer when it feels close to 1 g
// (not while the drone speeds up, brakes or shakes hard).
constexpr float ACCEL_TRUST_MIN_G = 0.85f;
constexpr float ACCEL_TRUST_MAX_G = 1.15f;

// Filter inside the MPU-6050: 2 = 94 Hz, 3 = 44 Hz (same as before), 4 = 21 Hz
constexpr uint8_t MPU_DLPF_SETTING = 3;

// Calibration (explained in section 4).
constexpr int CALIBRATION_SAMPLES = 500;         // one "still window": 500 samples = 1 s
constexpr float MAX_GYRO_SPREAD_DPS = 4.0f;      // more movement than this = "you moved it"
                                                 // (was 8). If the phone keeps showing
                                                 // "hold still" while the drone sits on
                                                 // the ground, key i shows the measured
                                                 // value: set this a little above it.
constexpr uint32_t GYRO_CAL_MAX_AGE_MS = 3000;   // arming needs a still window this recent
constexpr float LEVEL_CAL_MAX_DEG = 15.0f;       // level calibration refused above this
constexpr uint32_t LEVEL_CAL_TIMEOUT_MS = 6000;  // level calibration gives up after this

// ---------------------------------------------------------------------
// G. BENCH TEST (Serial Monitor keys 1-4, a, +, -)   PROPELLERS OFF!
// ---------------------------------------------------------------------
constexpr uint16_t TEST_START_DSHOT = 48;     // first test speed (the lowest)
constexpr uint16_t TEST_STEP_DSHOT = 10;      // + and - change it by this much
constexpr uint16_t TEST_MAX_DSHOT = 300;      // the test can never go above this
constexpr uint32_t TEST_SPIN_MS = 3000;       // each test spin lasts this long

// ---------------------------------------------------------------------
// H. FLIGHT LOG (section 10)
// ---------------------------------------------------------------------
constexpr uint32_t LOG_RATE_HZ = 50;   // flight recorder samples per second (while armed)
constexpr uint32_t LOG_SECONDS = 20;   // the recorder keeps the last this many seconds
                                       // (48 bytes per sample, RAM limit below)
constexpr int LOG_FLIGHTS = 8;         // flight summaries kept

// The compiler refuses obviously wrong settings:
static_assert(MOTOR_IDLE_DSHOT >= DSHOT_MIN_THROTTLE && MOTOR_IDLE_DSHOT < 400,
              "MOTOR_IDLE_DSHOT must be between 48 and 399");
static_assert(THROTTLE_CAP_PCT > 0.0f && THROTTLE_CAP_PCT <= MOTOR_MAX_PCT,
              "THROTTLE_CAP_PCT must be above 0 and not above MOTOR_MAX_PCT");
static_assert(MOTOR_MAX_PCT > 0.0f && MOTOR_MAX_PCT <= 100.0f,
              "MOTOR_MAX_PCT must be between 0 and 100");
static_assert(TEST_START_DSHOT >= DSHOT_MIN_THROTTLE && TEST_MAX_DSHOT <= 600,
              "Bench test values must be between 48 and 600");
static_assert(LOOP_INTERVAL_US >= 1000 && LOOP_INTERVAL_US <= 5000,
              "LOOP_INTERVAL_US must be between 1000 and 5000");
static_assert(I_LIMIT_PCT >= 0.0f && MAX_CORRECTION_PCT > 0.0f, "Check the PID limits");
static_assert(YAW_RATE_LIMIT > YAW_RATE_MAX && YAW_RATE_LIMIT < 500.0f,
              "YAW_RATE_LIMIT must be above YAW_RATE_MAX and below the sensor range (500)");
static_assert(FILTER_TAU_S > 0.0f && FILTER_TAU_DISARMED_S > 0.0f, "Filter times must be above 0");
static_assert(MAX_GYRO_SPREAD_DPS > 0.0f && CALIBRATION_SAMPLES >= 100,
              "Check the calibration settings");
static_assert(LOG_RATE_HZ >= 1 && LOG_RATE_HZ <= 1000000UL / LOOP_INTERVAL_US,
              "LOG_RATE_HZ must be between 1 and the loop rate");
// 2000 samples (40 s) did not fit: the ESP32 keeps fixed-size arrays in a
// separate RAM area, and the build failed with "dram0_0_seg overflowed".
static_assert(LOG_RATE_HZ * LOG_SECONDS <= 1200,
              "Flight log too big for the RAM: lower LOG_SECONDS or LOG_RATE_HZ");
static_assert(LOG_FLIGHTS >= 1 && LOG_FLIGHTS <= 32, "LOG_FLIGHTS must be between 1 and 32");

// #####################################################################
// ##   END OF SETTINGS. Below this line you should not need to       ##
// ##   change anything.                                              ##
// #####################################################################


// =====================================================================
// 1. PINS (only change these if you rewire)
// =====================================================================
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;

// MOTOR_PIN[0] drives M1 (rear-left),  [1] = M2 (front-left),
// [2] = M3 (rear-right), [3] = M4 (front-right).
constexpr int MOTOR_PIN[4] = {25, 27, 26, 13};

constexpr float RAD2DEG = 57.2957795f;

// Data types used below. (They must come before the first function,
// because the Arduino IDE adds function declarations at that point.)
struct ImuSample {
  float ax, ay, az;   // acceleration in g
  float gx, gy, gz;   // rotation speed in degrees/second
};

enum ImuRead { IMU_ERROR, IMU_NEW, IMU_OLD };

// Phone commands. The Wi-Fi task (core 0) writes them, the flight
// loop (core 1) reads them. A "spinlock" makes sure the loop always
// gets one complete copy, never half old and half new.
struct PhoneCommand {
  int throttle;            // 0 ... 100
  int yaw;                 // -100 ... 100
  int roll;                // -100 ... 100
  int pitch;               // -100 ... 100
  uint32_t lastMs;         // when the last control message arrived
  bool connected;          // a phone is connected right now
  uint32_t connectionId;   // changes every time a phone (re)connects
  bool armRequest;         // ARM was pressed (one attempt)
  bool stopRequest;        // STOP was pressed
  bool calRequest;         // LEVEL was pressed (start a level calibration)
};

// What the drone tells the phone.
enum DroneStatus : uint8_t {
  ST_DISARMED,
  ST_ARMED,
  ST_STOPPED,
  ST_LINK_LOST,
  ST_TILT,
  ST_SENSOR_FAULT,
  ST_NO_ARM_THROTTLE,
  ST_NO_ARM_LEVEL,
  ST_NO_ARM_TEST,
  ST_NO_ARM_ESC,
  ST_SPIN,
  ST_READY,          // disarmed, ARM will work
  ST_WAIT_STILL,     // disarmed, the gyro calibration is not recent: hold still
  ST_NO_LEVEL_CAL,   // no level calibration saved yet
  ST_CAL_RUNNING,    // level calibration in progress
  ST_CAL_DONE,       // level calibration saved
  ST_CAL_FAILED      // level calibration failed
};

// Result of saving a level calibration (finishLevelCal, section 11).
enum CalEvent : uint8_t { CAL_NONE, CAL_LEVEL_SAVED, CAL_LEVEL_FAILED };

// Sums for one still window (section 4).
struct StillWindow {
  double sumGX, sumGY, sumGZ, sumRoll, sumPitch, sumG;
  float minGX, maxGX, minGY, maxGY, minGZ, maxGZ;
  int count;
};

// The level calibration as it is stored in flash.
struct SavedLevel {
  uint32_t magic;      // LEVEL_MAGIC when the data is valid
  int32_t mount;       // IMU_MOUNT when it was measured
  float roll, pitch;   // offsets in degrees
};

// One flight recorder sample (section 10). Whole numbers save RAM:
// angles x100, rates x10, percentages x100.
struct LogSample {
  uint32_t tMs;                          // ms since this flight was armed
  uint16_t flight;                       // flight number since power-on
  int16_t roll, pitch;                   // estimated angle
  int16_t rollTarget, pitchTarget;       // angle the pilot asked for
  int16_t rollRate, pitchRate, yawRate;  // gyro, bias removed
  int16_t throttle;                      // ramped throttle, % above idle
  int16_t rollCorr, pitchCorr, yawCorr;  // PID output after the limits
  int16_t rollI, pitchI, yawI;           // I part of the PID
  uint16_t motor[4];                     // DShot value sent to M1-M4
  uint16_t accelMilliG;                  // size of the acceleration
  uint16_t linkAgeMs;                    // age of the last phone message
  uint8_t flags;                         // bit 0 accel used, bit 1 mixer clipped,
                                         // bit 2 correction at its limit
};

// Summary of one flight, from ARM to motor stop (section 10).
struct FlightSummary {
  uint16_t number;
  uint8_t endReason;            // DroneStatus that ended the flight
  uint32_t armMs;               // ms since power-on when it was armed
  uint32_t durationMs;
  float maxRoll, maxPitch;      // largest |angle|, degrees
  float maxYawRate;             // largest |yaw rate|, deg/s
  float maxThrottle;            // %
  float rollI, pitchI, yawI;    // I part at the end, % of motor range
  float maxRollI, maxPitchI;    // largest |I part|
  uint32_t loops;               // armed loops
  uint32_t accelUsed;           // loops where the accelerometer was trusted
  uint32_t corrLimited;         // loops where a correction hit its limit
  uint32_t mixClipped;          // loops where a motor hit idle or MOTOR_MAX_PCT
  uint32_t maxLinkAgeMs;        // longest gap between phone messages
  uint32_t overruns, i2cErrors, dshotErrors;   // during this flight
};

// Prints one line with the time since power-on in front, for example
//   [  12.345] ARMED, flight 1
void logEvent(const char *format, ...) __attribute__((format(printf, 1, 2)));
void logEvent(const char *format, ...) {
  char text[420];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  uint32_t ms = millis();
  Serial.printf("[%5lu.%03lu] %s\n", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000), text);
}


// =====================================================================
// 2. DSHOT300 OUTPUT (uses the ESP32's RMT hardware)
// =====================================================================
// One DShot message = 16 bits: 11 bits of throttle, 1 telemetry bit
// (always 0 here) and a 4-bit checksum. The ESC ignores any message
// whose checksum is wrong, so electrical noise cannot become throttle.
//
// DShot300 bit timing, with a 10 MHz RMT clock (1 tick = 0.1 us):
//   "1" bit: 2.5 us high, 0.8 us low
//   "0" bit: 1.2 us high, 2.1 us low
// Each message is sent ONCE per loop. If the program freezes, the
// messages stop and the ESC stops the motors.
constexpr uint32_t RMT_FREQ_HZ = 10000000;
constexpr uint16_t DSHOT_T1H = 25;
constexpr uint16_t DSHOT_T1L = 8;
constexpr uint16_t DSHOT_T0H = 12;
constexpr uint16_t DSHOT_T0L = 21;

rmt_data_t dshotBuffer[4][16];
#if ESP_ARDUINO_VERSION_MAJOR < 3
rmt_obj_t *rmtChannel[4] = {nullptr, nullptr, nullptr, nullptr};
#endif

uint16_t motorSent[4] = {0, 0, 0, 0};   // last value sent (for printing)
uint32_t dshotErrors = 0;

// Builds the 16-bit DShot message for one throttle value.
uint16_t dshotFrame(uint16_t value) {
  uint16_t packet = (uint16_t)(value << 1);   // telemetry bit = 0
  uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
  return (uint16_t)((packet << 4) | crc);
}

bool setupDshot() {
  for (int i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!rmtInit(MOTOR_PIN[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, RMT_FREQ_HZ)) {
      return false;
    }
    rmtSetEOT(MOTOR_PIN[i], LOW);   // line stays LOW between messages
#else
    rmtChannel[i] = rmtInit(MOTOR_PIN[i], true, RMT_MEM_64);
    if (rmtChannel[i] == nullptr) return false;
    rmtSetTick(rmtChannel[i], 100.0f);   // 100 ns per tick = 10 MHz
#endif
  }
  return true;
}

// Sends one DShot message to each of the 4 motors.
void sendDshot(const uint16_t value[4]) {
  for (int m = 0; m < 4; m++) {
    uint16_t v = value[m];
    if (v != DSHOT_STOP && v < DSHOT_MIN_THROTTLE) v = DSHOT_STOP;  // never a command
    if (v > DSHOT_MAX_THROTTLE) v = DSHOT_MAX_THROTTLE;
    motorSent[m] = v;

    uint16_t frame = dshotFrame(v);
    for (int b = 0; b < 16; b++) {
      bool one = (frame & (0x8000 >> b)) != 0;
      dshotBuffer[m][b].level0 = 1;
      dshotBuffer[m][b].duration0 = one ? DSHOT_T1H : DSHOT_T0H;
      dshotBuffer[m][b].level1 = 0;
      dshotBuffer[m][b].duration1 = one ? DSHOT_T1L : DSHOT_T0L;
    }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!rmtWriteAsync(MOTOR_PIN[m], dshotBuffer[m], 16)) dshotErrors++;
#else
    if (!rmtWrite(rmtChannel[m], dshotBuffer[m], 16)) dshotErrors++;
#endif
  }
}


// =====================================================================
// 3. MPU-6500 SENSOR (read directly, so every error is seen)
//    (the registers are the same as on the MPU-6050 and MPU-9250)
// =====================================================================
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t MPU_REG_SMPLRT_DIV = 0x19;
constexpr uint8_t MPU_REG_CONFIG = 0x1A;
constexpr uint8_t MPU_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU_REG_ACCEL_CONFIG2 = 0x1D;      // MPU-6500 / 9250 only
constexpr uint8_t MPU_REG_SIGNAL_PATH_RESET = 0x68;
constexpr uint8_t MPU_REG_INT_ENABLE = 0x38;
constexpr uint8_t MPU_REG_INT_STATUS = 0x3A;
constexpr uint8_t MPU_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;

constexpr float ACCEL_LSB_PER_G = 8192.0f;   // +-4 g range
constexpr float GYRO_LSB_PER_DPS = 65.5f;    // +-500 degrees/second range

uint8_t lastRaw[14];
uint32_t lastRawChangeUs = 0;   // last time the raw numbers changed
uint32_t i2cErrors = 0;

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t *buffer, uint8_t count) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  // (int, int) is the one version of requestFrom that is never ambiguous
  if (Wire.requestFrom((int)MPU_ADDR, (int)count) != count) return false;
  for (uint8_t i = 0; i < count; i++) buffer[i] = (uint8_t)Wire.read();
  return true;
}

bool setupSensor() {
  uint8_t id = 0;
  if (!mpuRead(MPU_REG_WHO_AM_I, &id, 1)) {
    Serial.println("ERROR: the motion sensor does not answer.");
    Serial.println("Check SDA (GPIO21), SCL (GPIO22), 3V3 and GND.");
    return false;
  }
  Serial.printf("Sensor WHO_AM_I = 0x%02X", (unsigned)id);
  // 0x68 = MPU-6050, 0x70 = MPU-6500, 0x71 = MPU-9250, 0x73 = MPU-9255
  // (some clone chips answer with other numbers and still work)
  bool knownId = (id == 0x68 || id == 0x70 || id == 0x71 || id == 0x73);
  bool isMpu6050 = (id == 0x68);
  if (id == 0x70) Serial.println("  (MPU-6500)");
  else if (id == 0x68) Serial.println("  (MPU-6050)");
  else if (id == 0x71) Serial.println("  (MPU-9250)");
  else if (id == 0x73) Serial.println("  (MPU-9255)");
  else Serial.println("  (unknown chip, trying anyway)");
  if (id == 0x00 || id == 0xFF) {
    Serial.println("ERROR: the sensor ID is 0x00 or 0xFF. Check the wiring.");
    return false;
  }
  if (!knownId) {
    Serial.println("WARNING: this ID is not one I know. If the angles look wrong, tell me the ID.");
  }

  bool ok = mpuWrite(MPU_REG_PWR_MGMT_1, 0x80);   // reset the sensor
  delay(100);
  if (!isMpu6050) {
    ok = ok && mpuWrite(MPU_REG_SIGNAL_PATH_RESET, 0x07);   // reset gyro, accel, temp paths
    delay(100);
  }
  ok = ok && mpuWrite(MPU_REG_PWR_MGMT_1, 0x01);  // wake up, use the gyro clock
  delay(10);
  ok = ok && mpuWrite(MPU_REG_SMPLRT_DIV, 0x00);  // new data 1000 times per second
  ok = ok && mpuWrite(MPU_REG_CONFIG, MPU_DLPF_SETTING & 0x07);
  ok = ok && mpuWrite(MPU_REG_GYRO_CONFIG, 0x08);   // +-500 degrees/second
  ok = ok && mpuWrite(MPU_REG_ACCEL_CONFIG, 0x08);  // +-4 g
  if (!isMpu6050) {
    // MPU-6500 / 9250: accelerometer filter 44.8 Hz at 1 kHz (like the gyro filter)
    ok = ok && mpuWrite(MPU_REG_ACCEL_CONFIG2, 0x03);
  }
  ok = ok && mpuWrite(MPU_REG_INT_ENABLE, 0x01);    // turn on the "new data" flag
  delay(50);

  if (!ok) Serial.println("ERROR: could not configure the sensor.");
  return ok;
}

// Turns sensor axes into drone axes (X front, Y left, Z up).
// The same turn is used for the accelerometer and the gyro.
void remapToBody(float sx, float sy, float sz, float &bx, float &by, float &bz) {
  switch (IMU_MOUNT) {
    case 1:  bx = -sy; by =  sx; break;   // arrow to the left
    case 2:  bx =  sy; by = -sx; break;   // arrow to the right
    case 3:  bx = -sx; by = -sy; break;   // arrow to the rear
    default: bx =  sx; by =  sy; break;   // arrow to the front
  }
  bz = sz;
}

// Reads the "new data" flag and all 14 data bytes in ONE transfer.
//   IMU_ERROR = the I2C transfer failed (loose wire, short, ...)
//   IMU_OLD   = the sensor has no new measurement since last time
//   IMU_NEW   = a fresh measurement is in "s"
ImuRead readSensor(ImuSample &s) {
  uint8_t b[15];
  if (!mpuRead(MPU_REG_INT_STATUS, b, 15)) return IMU_ERROR;

  if (memcmp(b + 1, lastRaw, 14) != 0) {
    memcpy(lastRaw, b + 1, 14);
    lastRawChangeUs = micros();
  }
  if ((b[0] & 0x01) == 0) return IMU_OLD;

  int16_t rax = (int16_t)((b[1] << 8) | b[2]);
  int16_t ray = (int16_t)((b[3] << 8) | b[4]);
  int16_t raz = (int16_t)((b[5] << 8) | b[6]);
  // b[7], b[8] = temperature (not used)
  int16_t rgx = (int16_t)((b[9] << 8) | b[10]);
  int16_t rgy = (int16_t)((b[11] << 8) | b[12]);
  int16_t rgz = (int16_t)((b[13] << 8) | b[14]);

  remapToBody(rax / ACCEL_LSB_PER_G, ray / ACCEL_LSB_PER_G, raz / ACCEL_LSB_PER_G,
              s.ax, s.ay, s.az);
  remapToBody(rgx / GYRO_LSB_PER_DPS, rgy / GYRO_LSB_PER_DPS, rgz / GYRO_LSB_PER_DPS,
              s.gx, s.gy, s.gz);
  return IMU_NEW;
}


// =====================================================================
// 4. CALIBRATION AND ANGLE ESTIMATE
// =====================================================================
// Two calibrations, for two different errors:
//
//  GYRO BIAS (automatic, before every flight). A gyro that does not move
//  still reads a small number on each axis (its "bias"), and the bias
//  changes as the chip warms up. While the drone is DISARMED, the gyro
//  is averaged over windows of 1 s. When a window shows the drone was
//  still, its average becomes the new bias. Arming needs a still window
//  that ended less than GYRO_CAL_MAX_AGE_MS ago, so the bias in use is
//  the one measured on the ground just before take-off. The surface
//  does NOT need to be level for this.
//
//  LEVEL (once). The sensor is never mounted perfectly flat. The level
//  calibration measures how far off it is, on a LEVEL surface, and
//  saves that in flash, so it survives power-off and new uploads. Do it
//  again only after the sensor is moved or remounted, or IMU_MOUNT is
//  changed. Start it with the LEVEL button on the phone or the key c.
//
// Why both matter for a drone that leans:
//  - The level offset is what the drone treats as "level". Version 1.2
//    measured it at every power-on, on whatever surface the drone stood
//    on. Powered on with one side 3 degrees low, it flew 3 degrees
//    tilted for the whole flight, and drifted.
//  - A gyro bias error also becomes a tilt. The angle filter settles at
//      angle error = gyro bias error x FILTER_TAU_S
//    so 3 deg/s left over from a shaky calibration = 3 x 0.8 = 2.4 deg.
constexpr uint32_t LEVEL_MAGIC = 0x314C564CUL;   // "LVL1"

float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float rollOffset = 0.0f, pitchOffset = 0.0f;

float rollAngle = 0.0f, pitchAngle = 0.0f;               // degrees
float rollRate = 0.0f, pitchRate = 0.0f, yawRate = 0.0f;  // degrees/second
bool attitudeStarted = false;    // the angle was set from the accelerometer once
bool lastAccelUsed = false;      // the last sample corrected the angle
float lastAccelG = 1.0f;         // size of the last acceleration, in g

bool levelCalSaved = false;      // a valid level calibration is in use
bool levelCalRunning = false;    // the next still window will be saved as level
uint32_t levelCalStartMs = 0;
bool levelMeasured = false;      // a still window was measured, not saved yet
float measuredRoll = 0.0f, measuredPitch = 0.0f;

bool gyroCalOk = false;          // the gyro bias was measured since power-on
uint32_t gyroCalMs = 0;          // when the last still window ended
float lastWindowSpread = 0.0f;   // movement seen in the last window (deg/s)
float lastWindowG = 1.0f;        // average acceleration in the last window (g)
uint32_t windowsStill = 0, windowsMoved = 0;

StillWindow stillWin;
Preferences prefs;

float accelRollDeg(const ImuSample &s) {
  return atan2f(s.ay, s.az) * RAD2DEG;
}
float accelPitchDeg(const ImuSample &s) {
  return atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD2DEG;
}

void resetStillWindow() {
  StillWindow &w = stillWin;
  w.sumGX = w.sumGY = w.sumGZ = w.sumRoll = w.sumPitch = w.sumG = 0.0;
  w.minGX = w.minGY = w.minGZ = 1e6f;
  w.maxGX = w.maxGY = w.maxGZ = -1e6f;
  w.count = 0;
}

// Reads the level calibration from flash. Without one, arming is refused.
void loadLevelCalibration() {
  SavedLevel s;
  memset(&s, 0, sizeof(s));
  bool found = false;
  if (prefs.begin("quad", true)) {   // read-only; fails if nothing was ever saved
    found = prefs.getBytesLength("level") == sizeof(s) &&
            prefs.getBytes("level", &s, sizeof(s)) == sizeof(s);
    prefs.end();
  }
  if (!found || s.magic != LEVEL_MAGIC || !isfinite(s.roll) || !isfinite(s.pitch)) {
    logEvent("Level calibration: none saved. Put the drone on a LEVEL surface and press "
             "LEVEL on the phone (or key c). Arming is refused until then.");
    return;
  }
  if (s.mount != IMU_MOUNT) {
    logEvent("Level calibration: saved with IMU_MOUNT = %ld, now %d. Do it again.",
             (long)s.mount, IMU_MOUNT);
    return;
  }
  rollOffset = s.roll;
  pitchOffset = s.pitch;
  levelCalSaved = true;
  logEvent("Level calibration loaded from flash: roll %.2f  pitch %.2f deg", rollOffset, pitchOffset);
}

bool saveLevelCalibration(float roll, float pitch) {
  SavedLevel s;
  s.magic = LEVEL_MAGIC;
  s.mount = IMU_MOUNT;
  s.roll = roll;
  s.pitch = pitch;
  if (!prefs.begin("quad", false)) return false;
  bool ok = prefs.putBytes("level", &s, sizeof(s)) == sizeof(s);
  prefs.end();
  return ok;
}

// Called with every NEW sensor sample while disarmed and no bench test
// runs. After CALIBRATION_SAMPLES samples (1 s) it decides whether the
// drone was still. If yes, the window's gyro average becomes the gyro
// bias, and, if a level calibration was asked for, the window's
// accelerometer angle is kept for finishLevelCal().
void stillWindowStep(const ImuSample &s, uint32_t nowMs) {
  StillWindow &w = stillWin;
  w.sumGX += s.gx;
  w.sumGY += s.gy;
  w.sumGZ += s.gz;
  w.minGX = min(w.minGX, s.gx); w.maxGX = max(w.maxGX, s.gx);
  w.minGY = min(w.minGY, s.gy); w.maxGY = max(w.maxGY, s.gy);
  w.minGZ = min(w.minGZ, s.gz); w.maxGZ = max(w.maxGZ, s.gz);
  w.sumRoll += accelRollDeg(s);
  w.sumPitch += accelPitchDeg(s);
  w.sumG += sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
  w.count++;
  if (w.count < CALIBRATION_SAMPLES) return;

  float spread = max(max(w.maxGX - w.minGX, w.maxGY - w.minGY), w.maxGZ - w.minGZ);
  float avgG = (float)(w.sumG / w.count);
  float biasX = (float)(w.sumGX / w.count);
  float biasY = (float)(w.sumGY / w.count);
  float biasZ = (float)(w.sumGZ / w.count);
  float levelRoll = (float)(w.sumRoll / w.count);
  float levelPitch = (float)(w.sumPitch / w.count);
  resetStillWindow();
  lastWindowSpread = spread;
  lastWindowG = avgG;

  bool oneG = avgG > 0.8f && avgG < 1.2f;
  if (spread > MAX_GYRO_SPREAD_DPS || !oneG) {
    windowsMoved++;
    if (!gyroCalOk) {   // only before the first success, so carrying the drone does not flood the log
      if (!oneG) {
        logEvent("Gyro calibration waiting: the accelerometer reads %.2f g (should be about 1.00 g)", avgG);
      } else {
        logEvent("Gyro calibration waiting: the drone moves (%.1f deg/s, limit %.1f). "
                 "Put it down and keep it still.", spread, MAX_GYRO_SPREAD_DPS);
      }
    }
    return;
  }

  // The drone was still: this window's average is the new gyro bias.
  static float loggedX = 0.0f, loggedY = 0.0f, loggedZ = 0.0f;   // bias at the last log line
  gyroBiasX = biasX;
  gyroBiasY = biasY;
  gyroBiasZ = biasZ;
  windowsStill++;
  gyroCalMs = nowMs;
  float drift = max(max(fabsf(biasX - loggedX), fabsf(biasY - loggedY)), fabsf(biasZ - loggedZ));
  if (!gyroCalOk || drift > 0.5f) {
    logEvent("Gyro %s: bias X %.2f  Y %.2f  Z %.2f deg/s (movement %.2f deg/s)",
             gyroCalOk ? "bias changed (chip warming up)" : "calibrated", biasX, biasY, biasZ, spread);
    loggedX = biasX;
    loggedY = biasY;
    loggedZ = biasZ;
  }
  gyroCalOk = true;

  if (levelCalRunning) {
    levelCalRunning = false;
    measuredRoll = levelRoll;
    measuredPitch = levelPitch;
    levelMeasured = true;   // saved by finishLevelCal() (section 11)
  }
}

// Complementary filter: the gyro tracks fast changes, the
// accelerometer slowly pulls the angle back to the truth.
// tau = FILTER_TAU_S in flight, FILTER_TAU_DISARMED_S on the ground.
void updateAttitude(const ImuSample &s, float dt, float tau) {
  rollRate = s.gx - gyroBiasX;
  pitchRate = s.gy - gyroBiasY;
  yawRate = s.gz - gyroBiasZ;

  float accRoll = accelRollDeg(s) - rollOffset;
  float accPitch = accelPitchDeg(s) - pitchOffset;
  float g = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
  lastAccelG = g;
  lastAccelUsed = g > ACCEL_TRUST_MIN_G && g < ACCEL_TRUST_MAX_G;

  // First sample after power-on: start from the accelerometer angle
  // instead of 0, so the angle is right from the start.
  if (!attitudeStarted) {
    rollAngle = accRoll;
    pitchAngle = accPitch;
    attitudeStarted = true;
    return;
  }

  // The gyro measures turning around the DRONE's axes. The angles are
  // measured around tilted axes, so while yawing and tilted the two
  // do not match. These Euler-rate formulas convert one into the other.
  float phi = rollAngle / RAD2DEG;
  float th = pitchAngle / RAD2DEG;
  float cosTh = cosf(th);
  if (cosTh < 0.5f) cosTh = 0.5f;   // never divide by a tiny number
  float rollEuler = rollRate + (pitchRate * sinf(phi) + yawRate * cosf(phi)) * sinf(th) / cosTh;
  float pitchEuler = pitchRate * cosf(phi) - yawRate * sinf(phi);
  float rollGyro = rollAngle + rollEuler * dt;
  float pitchGyro = pitchAngle + pitchEuler * dt;

  if (lastAccelUsed) {
    float alpha = tau / (tau + dt);
    rollAngle = alpha * rollGyro + (1.0f - alpha) * accRoll;
    pitchAngle = alpha * pitchGyro + (1.0f - alpha) * accPitch;
  } else {
    rollAngle = rollGyro;     // accelerometer not trusted right now
    pitchAngle = pitchGyro;
  }
}


// =====================================================================
// 5. PID CONTROLLER (same idea as your old one)
// =====================================================================
// P pushes against the tilt, I fixes a tilt that stays, D brakes the
// tilting using the gyro speed directly.
struct AnglePID {
  float kp, ki, kd;
  float integral = 0.0f;

  AnglePID(float p, float i, float d) : kp(p), ki(i), kd(d) {}

  float update(float target, float angle, float rate, float dt, bool integrate) {
    float error = target - angle;
    if (integrate && ki > 0.0f) {
      integral += error * dt;
      float maxIntegral = I_LIMIT_PCT / ki;   // so ki * integral stays within I_LIMIT_PCT
      integral = constrain(integral, -maxIntegral, maxIntegral);
    }
    return kp * error + ki * integral - kd * rate;
  }

  void reset() { integral = 0.0f; }

  // What the I part adds right now, in % of the motor range (for the log).
  float iTerm() const { return ki * integral; }
};

AnglePID rollPID(ROLL_KP, ROLL_KI, ROLL_KD);
AnglePID pitchPID(PITCH_KP, PITCH_KI, PITCH_KD);
float yawIntegral = 0.0f;


// =====================================================================
// 6. PHONE COMMANDS SHARED BETWEEN THE TWO CORES
// =====================================================================
PhoneCommand shared = {0, 0, 0, 0, 0, false, 0, false, false, false};
portMUX_TYPE cmdMux = portMUX_INITIALIZER_UNLOCKED;

// Status, written by the flight loop, sent to the phone by the Wi-Fi task.
volatile uint8_t droneStatus = ST_DISARMED;
volatile bool droneArmed = false;

const char *statusText(uint8_t st) {
  switch (st) {
    case ST_ARMED:           return "ARMED - motors are live!";
    case ST_STOPPED:         return "STOPPED";
    case ST_LINK_LOST:       return "Link lost - motors were stopped";
    case ST_TILT:            return "Tilt too big - motors were stopped";
    case ST_SENSOR_FAULT:    return "SENSOR FAULT - restart the drone";
    case ST_NO_ARM_THROTTLE: return "Not armed: throttle must be 0";
    case ST_NO_ARM_LEVEL:    return "Not armed: put the drone level";
    case ST_NO_ARM_TEST:     return "Not armed: bench test is running";
    case ST_NO_ARM_ESC:      return "Not armed: ESC still starting, wait 3 s";
    case ST_SPIN:            return "Spinning too fast - motors were stopped";
    case ST_READY:           return "DISARMED - ready to arm";
    case ST_WAIT_STILL:      return "DISARMED - hold still 1 s (gyro calibration)";
    case ST_NO_LEVEL_CAL:    return "No level calibration: put the drone on a level surface, press LEVEL";
    case ST_CAL_RUNNING:     return "Level calibration: keep the drone still...";
    case ST_CAL_DONE:        return "Level calibration saved";
    case ST_CAL_FAILED:      return "Level calibration failed: drone moved or surface not level";
    default:                 return "DISARMED";
  }
}


// =====================================================================
// 7. PHONE CONTROL PAGE
// =====================================================================
// LEFT stick:  slide up/down = throttle (stays where you leave it),
//              slide left/right = turn (springs back to 0).
// RIGHT stick: tilt (springs back to level).
// Both sticks move RELATIVE to where your finger lands, so touching a
// stick never makes the throttle jump. Each stick follows only the
// finger that touched it first, so two fingers work correctly.
const char PAGE[] = R"rawliteral(
<!DOCTYPE html><html><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Drone</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;
 touch-action:none;-webkit-user-select:none;user-select:none;overflow:hidden}
#top{display:flex;gap:8px;padding:8px}
button{border:0;border-radius:10px;color:#fff;font-size:22px;padding:14px;touch-action:none}
#stop{flex:2;background:#c22;font-size:34px;padding:20px}
#arm{flex:1;background:#286}
#lvl{flex:1;background:#456;font-size:17px}
#lg{float:right;color:#6af}
#st{margin:0 8px;padding:6px;border-radius:8px;background:#333;font-size:18px}
#st.armed{background:#b50}
#st.bad{background:#822}
#info{padding:6px 8px;font-size:16px}
#sticks{display:flex;gap:10px;padding:0 8px}
.stick{position:relative;flex:1;height:55vh;max-height:340px;background:#262626;border-radius:14px;touch-action:none}
.knob{position:absolute;width:46px;height:46px;margin:-23px 0 0 -23px;border-radius:50%;background:#6af;left:50%;top:50%;pointer-events:none}
.lbl{position:absolute;left:4px;right:4px;bottom:6px;font-size:13px;color:#999;text-align:center;pointer-events:none}
</style></head><body>
<div id="top"><button id="stop">STOP</button><button id="arm">ARM</button><button id="lvl">LEVEL</button></div>
<div id="st">connecting...</div>
<div id="info">Throttle <b id="tv">0</b>% &nbsp; Turn <span id="yv">0</span> &nbsp; Tilt <span id="rv">0</span> / <span id="pv">0</span><a id="lg" href="/log" target="_blank">log</a></div>
<div id="sticks">
<div class="stick" id="L"><div class="knob" id="lk"></div><div class="lbl">LEFT: up/down = throttle (stays)<br>left/right = turn</div></div>
<div class="stick" id="R"><div class="knob" id="rk"></div><div class="lbl">RIGHT: tilt<br>(springs back)</div></div>
</div>
<script>
var thr=0,yaw=0,roll=0,pitch=0,armed=false,ws=null,thrLock=true;
function $(id){return document.getElementById(id);}
function clamp(v,a,b){return Math.max(a,Math.min(b,v));}
function draw(){
 $('lk').style.left=(50+yaw*0.4)+'%';
 $('lk').style.top=(90-thr*0.8)+'%';
 $('rk').style.left=(50+roll*0.4)+'%';
 $('rk').style.top=(50-pitch*0.4)+'%';
 $('tv').textContent=thr;$('yv').textContent=yaw;
 $('rv').textContent=roll;$('pv').textContent=pitch;
}
function show(text,cls){var s=$('st');s.textContent=text;s.className=cls||'';}
function send(m){if(ws&&ws.readyState===1)ws.send(m);}
// Throttle to 0, and ignore the left stick until the finger is lifted.
function zeroThrottle(){thr=0;thrLock=true;draw();}
// Each stick follows ONE finger only: the one that touched it first.
function track(el,down,move,up){
 var id=null;
 el.addEventListener('pointerdown',function(e){
  e.preventDefault();
  if(id!==null)return;
  id=e.pointerId;
  try{el.setPointerCapture(id);}catch(x){}
  down(e);
 });
 el.addEventListener('pointermove',function(e){
  if(e.pointerId!==id)return;
  e.preventDefault();move(e);
 });
 function end(e){if(e.pointerId!==id)return;id=null;up(e);}
 el.addEventListener('pointerup',end);
 el.addEventListener('pointercancel',end);
}
var L=$('L'),lx=0,ly=0,thrStart=0;
track(L,function(e){lx=e.clientX;ly=e.clientY;thrStart=thr;thrLock=false;},
 function(e){
  var r=L.getBoundingClientRect();
  yaw=clamp(Math.round((e.clientX-lx)/(r.width/2)*100),-100,100);
  if(!thrLock)thr=clamp(Math.round(thrStart-(e.clientY-ly)/r.height*100),0,100);
  draw();
 },
 function(){yaw=0;draw();});
var R=$('R'),rx=0,ry=0;
track(R,function(e){rx=e.clientX;ry=e.clientY;},
 function(e){
  var r=R.getBoundingClientRect();
  roll=clamp(Math.round((e.clientX-rx)/(r.width/2)*100),-100,100);
  pitch=clamp(Math.round(-(e.clientY-ry)/(r.height/2)*100),-100,100);
  draw();
 },
 function(){roll=0;pitch=0;draw();});
// STOP acts the moment the finger touches it (not when it is lifted).
$('stop').addEventListener('pointerdown',function(e){
 e.preventDefault();zeroThrottle();send('STOP');show('STOP sent','bad');
});
$('arm').addEventListener('click',function(){
 if(thr!==0){show('Throttle must be 0 to arm','bad');return;}
 send('ARM');
});
// Level calibration. Never while armed: the question box would pause
// this page, the commands would stop and the drone would see "link lost".
$('lvl').addEventListener('click',function(){
 if(armed)return;
 if(confirm('Level calibration: is the drone on a LEVEL surface, motors off, and still?'))send('LEVEL');
});
// LEVEL and the log link are hidden while armed.
function armedView(a){var v=a?'hidden':'visible';$('lvl').style.visibility=v;$('lg').style.visibility=v;}
// Leaving the page (other app, screen off) stops the motors.
document.addEventListener('visibilitychange',function(){
 if(document.hidden){zeroThrottle();send('STOP');}
});
function connect(){
 ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=function(){zeroThrottle();show('connected - DISARMED');};
 ws.onmessage=function(m){
  var p=String(m.data).split('|');
  if(p[0]!=='S')return;
  var a=(p[1]==='1');
  if(armed&&!a)zeroThrottle();
  armed=a;armedView(a);
  show(p.slice(2).join('|'),a?'armed':'');
 };
 ws.onclose=function(){
  armed=false;armedView(false);zeroThrottle();show('NO LINK - reconnecting...','bad');
  setTimeout(connect,1000);
 };
}
connect();
setInterval(function(){send('C,'+thr+','+yaw+','+roll+','+pitch);},40);
draw();
</script></body></html>
)rawliteral";


// =====================================================================
// 8. WI-FI, WEB PAGE AND WEBSOCKET (runs on core 0)
// =====================================================================
WebServer server(80);              // serves the page
WebSocketsServer webSocket(81);    // fast two-way link to the page

int activeClient = -1;             // the one phone we listen to (-1 = none)
bool forceStatusSend = false;

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html", PAGE);
}

// Messages from the page:
//   "C,thr,yaw,roll,pitch"  every 40 ms (25 times per second)
//   "ARM"                   ARM button
//   "STOP"                  STOP button (sent instantly)
//   "LEVEL"                 LEVEL button (level calibration)
void handlePhoneMessage(const uint8_t *data, size_t length, uint32_t nowMs) {
  char msg[40];
  if (length == 0 || length >= sizeof(msg)) return;
  memcpy(msg, data, length);
  msg[length] = '\0';

  if (strcmp(msg, "STOP") == 0) {
    portENTER_CRITICAL(&cmdMux);
    shared.stopRequest = true;
    shared.armRequest = false;
    shared.throttle = 0;
    portEXIT_CRITICAL(&cmdMux);
    return;
  }

  if (strcmp(msg, "ARM") == 0) {
    portENTER_CRITICAL(&cmdMux);
    shared.armRequest = true;
    portEXIT_CRITICAL(&cmdMux);
    return;
  }

  if (strcmp(msg, "LEVEL") == 0) {
    portENTER_CRITICAL(&cmdMux);
    shared.calRequest = true;
    portEXIT_CRITICAL(&cmdMux);
    return;
  }

  int t, y, r, p;
  char extra;
  // Exactly 4 numbers, nothing after them. Anything else is ignored.
  if (sscanf(msg, "C,%d,%d,%d,%d%c", &t, &y, &r, &p, &extra) != 4) return;
  if (t < 0 || t > 100 || y < -100 || y > 100 ||
      r < -100 || r > 100 || p < -100 || p > 100) return;

  portENTER_CRITICAL(&cmdMux);
  shared.throttle = t;
  shared.yaw = y;
  shared.roll = r;
  shared.pitch = p;
  shared.lastMs = nowMs;
  portEXIT_CRITICAL(&cmdMux);
}

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  uint32_t nowMs = millis();

  if (type == WStype_CONNECTED) {
    // The newest connection takes over. The old one is closed, and
    // because connectionId changes, the drone disarms.
    if (activeClient >= 0 && activeClient != num) {
      webSocket.disconnect((uint8_t)activeClient);
    }
    activeClient = num;
    portENTER_CRITICAL(&cmdMux);
    shared.connected = true;
    shared.connectionId++;
    shared.throttle = 0;
    shared.yaw = 0;
    shared.roll = 0;
    shared.pitch = 0;
    shared.armRequest = false;   // an old ARM never carries over
    shared.calRequest = false;
    shared.lastMs = nowMs;
    portEXIT_CRITICAL(&cmdMux);
    forceStatusSend = true;
    logEvent("Phone connected (client %u)", (unsigned)num);
  } else if (type == WStype_DISCONNECTED) {
    if (num == activeClient) {
      activeClient = -1;
      portENTER_CRITICAL(&cmdMux);
      shared.connected = false;
      shared.armRequest = false;
      shared.calRequest = false;
      shared.throttle = 0;
      portEXIT_CRITICAL(&cmdMux);
      logEvent("Phone disconnected (client %u)", (unsigned)num);
    }
  } else if (type == WStype_TEXT) {
    if (num == activeClient) handlePhoneMessage(payload, length, nowMs);
  }
}

// Sends the drone's status to the phone when it changes, and at
// least 4 times per second.
void sendStatus() {
  static uint8_t lastStatus = 255;
  static bool lastArmed = false;
  static uint32_t lastSendMs = 0;
  if (activeClient < 0) return;

  uint8_t st = droneStatus;
  bool a = droneArmed;
  uint32_t nowMs = millis();
  if (!forceStatusSend && st == lastStatus && a == lastArmed && nowMs - lastSendMs < 250) return;

  forceStatusSend = false;
  lastStatus = st;
  lastArmed = a;
  lastSendMs = nowMs;

  char msg[120];
  snprintf(msg, sizeof(msg), "S|%d|%s", a ? 1 : 0, statusText(st));
  webSocket.sendTXT((uint8_t)activeClient, msg);
}

void webTask(void *parameter) {
  (void)parameter;
  while (true) {
    server.handleClient();
    webSocket.loop();
    sendStatus();
    vTaskDelay(1);
  }
}


// =====================================================================
// 9. FLIGHT STATE
// =====================================================================
bool armed = false;
bool sensorFault = false;          // latched: needs a restart
uint8_t flightStatus = ST_DISARMED;
float throttlePct = 0.0f;          // ramped throttle, % above idle
uint32_t seenConnectionId = 0;
uint32_t escReadyMs = 0;           // arming allowed after this time
uint32_t lastFreshUs = 0;          // last time we got NEW sensor data
uint32_t loopOverruns = 0;
bool printOn = true;

bool testActive = false;
uint8_t testMask = 0;
uint16_t testValue = TEST_START_DSHOT;
uint32_t testEndMs = 0;

void endFlight(uint8_t reason, uint32_t nowMs);   // section 10

// Motors off, disarmed. Arming again needs a new ARM press.
void stopMotors(uint8_t reason, const char *message) {
  uint8_t why = sensorFault ? (uint8_t)ST_SENSOR_FAULT : reason;
  if (message != nullptr) logEvent("%s", message);
  if (armed) endFlight(why, millis());   // before the reset: the summary keeps the I parts
  armed = false;
  throttlePct = 0.0f;
  rollPID.reset();
  pitchPID.reset();
  yawIntegral = 0.0f;
  flightStatus = why;
}

uint16_t pctToDshot(float pct) {
  float v = MOTOR_IDLE_DSHOT + pct / 100.0f * (DSHOT_MAX_THROTTLE - MOTOR_IDLE_DSHOT);
  return (uint16_t)(v + 0.5f);
}

// Mixing: turns throttle + corrections into one value per motor.
//   Roll  raises one side and lowers the other.
//   Pitch raises the front and lowers the rear (or the opposite).
//   Yaw   speeds up one spin direction and slows the other.
// If a motor would go above MOTOR_MAX_PCT, ALL motors are lowered
// together, so the balance correction is kept.
// Returns true when a motor was cut at idle or at MOTOR_MAX_PCT: in that
// loop the drone got less correction than the PID asked for (logged).
bool mixMotors(float rollCorr, float pitchCorr, float yawCorr, uint16_t out[4]) {
  float m[4];
  m[0] = throttlePct + pitchCorr + rollCorr + yawCorr;  // M1 rear-left,   CW
  m[1] = throttlePct - pitchCorr + rollCorr - yawCorr;  // M2 front-left,  CCW
  m[2] = throttlePct + pitchCorr - rollCorr - yawCorr;  // M3 rear-right,  CCW
  m[3] = throttlePct - pitchCorr - rollCorr + yawCorr;  // M4 front-right, CW

  bool clipped = false;
  float highest = max(max(m[0], m[1]), max(m[2], m[3]));
  if (highest > MOTOR_MAX_PCT) {
    float shift = highest - MOTOR_MAX_PCT;
    for (int i = 0; i < 4; i++) m[i] -= shift;
    clipped = true;
  }
  for (int i = 0; i < 4; i++) {
    if (m[i] < 0.0f) clipped = true;
    m[i] = constrain(m[i], 0.0f, MOTOR_MAX_PCT);   // never below idle while flying
    out[i] = pctToDshot(m[i]);
  }
  return clipped;
}


// =====================================================================
// 10. LOGGING: FLIGHT SUMMARIES AND FLIGHT RECORDER
// =====================================================================
// Serial Monitor: every event is one line with the time since power-on
// in front ([  12.345] ...). After every flight a one-line summary is
// printed and kept (the last LOG_FLIGHTS of them).
//
// Flight recorder: while ARMED, one sample is stored LOG_RATE_HZ times
// per second in a ring buffer in RAM, so it always holds the last
// LOG_SECONDS of flying. It is kept after the motors stop, so after a
// bad flight you can read what happened just before:
//   phone (connected to the drone's Wi-Fi):
//     http://192.168.4.1/log       view
//     http://192.168.4.1/log.csv   download (for a spreadsheet)
//   Serial Monitor: key d
// The buffer is in RAM: power-off or a restart clears it. Read it
// before you arm again, or the new flight overwrites it.
//
// Columns (one row per sample):
//   flight, t_s            flight number, seconds since ARM
//   roll, pitch            estimated angle, degrees
//   roll_target, ...       angle the pilot asked for
//   roll_rate ... yaw_rate gyro, deg/s
//   throttle               % above idle
//   roll_corr ... yaw_corr PID output after the limits, % of the motor range
//   roll_i ... yaw_i       the I part of that output. P = KP x (target - angle)
//                          and D = -KD x rate can be worked out from the row.
//   m1 ... m4              DShot value sent to each motor
//   acc_g, acc_used        size of the acceleration; 1 = used by the angle filter
//   mix_clip               1 = a motor was cut at idle or at MOTOR_MAX_PCT
//   corr_limit             1 = a correction hit MAX_CORRECTION_PCT
//   link_age_ms            age of the last phone message
constexpr uint32_t LOG_SAMPLES = LOG_RATE_HZ * LOG_SECONDS;
constexpr uint32_t LOG_EVERY_N_LOOPS = (1000000UL / LOOP_INTERVAL_US) / LOG_RATE_HZ;
constexpr int LOG_HEADER_LINES = 4;   // lines starting with # before the flight summaries
constexpr size_t LOG_LINE_MAX = 400;  // longest log line, with its '\n'

LogSample logBuf[LOG_SAMPLES];
uint32_t logHead = 0;                 // where the next sample goes
uint32_t logCount = 0;                // samples stored (up to LOG_SAMPLES)
FlightSummary flightLog[LOG_FLIGHTS];
uint32_t flightsEnded = 0;            // flights finished since power-on
FlightSummary curFlight;              // the flight in progress
uint16_t flightNumber = 0;
uint32_t startOverruns = 0, startI2cErrors = 0, startDshotErrors = 0;
int resetReason = 0;                  // why the ESP32 started (esp_reset_reason)

// The web task (core 0) reads the log while the flight loop (core 1)
// may write it: every copy in or out happens under this lock.
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

const char *resetReasonText(int r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power on";
    case ESP_RST_EXT:       return "reset pin";
    case ESP_RST_SW:        return "software restart";
    case ESP_RST_PANIC:     return "CRASH (program error)";
    case ESP_RST_INT_WDT:   return "CRASH (interrupt watchdog)";
    case ESP_RST_TASK_WDT:  return "FREEZE (task watchdog)";
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dropped)";
    default:                return "other";
  }
}

// Float -> whole number with "scale" (e.g. 100 = two decimals), clamped.
int16_t toI16(float v, float scale) {
  float x = v * scale;
  if (!(x > -32767.0f)) return -32767;   // also catches NaN
  if (x > 32767.0f) return 32767;
  return (int16_t)lroundf(x);
}

// snprintf returns the length it WANTED to write: this is what it wrote.
int clampLen(int n, size_t size) {
  if (n < 0) return 0;
  return n < (int)size ? n : (int)size - 1;
}

void beginFlight(uint32_t nowMs) {
  flightNumber++;
  memset(&curFlight, 0, sizeof(curFlight));
  curFlight.number = flightNumber;
  curFlight.armMs = nowMs;
  startOverruns = loopOverruns;
  startI2cErrors = i2cErrors;
  startDshotErrors = dshotErrors;
}

// Called once per loop while armed.
void flightStatsStep(bool corrLimited, bool mixClipped, int32_t linkAgeMs) {
  FlightSummary &f = curFlight;
  f.loops++;
  f.maxRoll = max(f.maxRoll, fabsf(rollAngle));
  f.maxPitch = max(f.maxPitch, fabsf(pitchAngle));
  f.maxYawRate = max(f.maxYawRate, fabsf(yawRate));
  f.maxThrottle = max(f.maxThrottle, throttlePct);
  f.maxRollI = max(f.maxRollI, fabsf(rollPID.iTerm()));
  f.maxPitchI = max(f.maxPitchI, fabsf(pitchPID.iTerm()));
  if (lastAccelUsed) f.accelUsed++;
  if (corrLimited) f.corrLimited++;
  if (mixClipped) f.mixClipped++;
  if (linkAgeMs > 0 && (uint32_t)linkAgeMs > f.maxLinkAgeMs) f.maxLinkAgeMs = (uint32_t)linkAgeMs;
}

// One line, no '\n'. Returns its length.
int formatSummary(const FlightSummary &f, char *buf, size_t size) {
  float pct = f.loops > 0 ? 100.0f / (float)f.loops : 0.0f;
  int n = snprintf(buf, size,
      "Flight %u: armed at %.1f s, %.1f s long, ended: %s | max roll %.1f pitch %.1f deg, "
      "yaw %.0f deg/s, throttle %.0f%% | I at end roll %+.2f pitch %+.2f yaw %+.2f, max %.2f / %.2f "
      "(limit %.1f) | accel used %.0f%% | corr at limit %.0f%% | motor clipped %.0f%% | "
      "longest link gap %lu ms | late %lu i2c %lu dshot %lu",
      (unsigned)f.number, f.armMs / 1000.0f, f.durationMs / 1000.0f, statusText(f.endReason),
      f.maxRoll, f.maxPitch, f.maxYawRate, f.maxThrottle,
      f.rollI, f.pitchI, f.yawI, f.maxRollI, f.maxPitchI, I_LIMIT_PCT,
      f.accelUsed * pct, f.corrLimited * pct, f.mixClipped * pct,
      (unsigned long)f.maxLinkAgeMs, (unsigned long)f.overruns,
      (unsigned long)f.i2cErrors, (unsigned long)f.dshotErrors);
  return clampLen(n, size);
}

// Called by stopMotors() when an armed flight ends.
void endFlight(uint8_t reason, uint32_t nowMs) {
  FlightSummary &f = curFlight;
  f.endReason = reason;
  f.durationMs = nowMs - f.armMs;
  f.rollI = rollPID.iTerm();
  f.pitchI = pitchPID.iTerm();
  f.yawI = YAW_SIGN * YAW_KI * yawIntegral;   // the share of yaw_corr that comes from I
  f.overruns = loopOverruns - startOverruns;
  f.i2cErrors = i2cErrors - startI2cErrors;
  f.dshotErrors = dshotErrors - startDshotErrors;
  portENTER_CRITICAL(&logMux);
  flightLog[flightsEnded % LOG_FLIGHTS] = f;
  flightsEnded++;
  portEXIT_CRITICAL(&logMux);

  char line[LOG_LINE_MAX];
  formatSummary(f, line, sizeof(line));
  logEvent("%s", line);
}

void recordSample(uint32_t nowMs, float targetRoll, float targetPitch,
                  float rollCorr, float pitchCorr, float yawCorr,
                  uint8_t flags, int32_t linkAgeMs) {
  LogSample s;
  s.tMs = nowMs - curFlight.armMs;
  s.flight = curFlight.number;
  s.roll = toI16(rollAngle, 100.0f);
  s.pitch = toI16(pitchAngle, 100.0f);
  s.rollTarget = toI16(targetRoll, 100.0f);
  s.pitchTarget = toI16(targetPitch, 100.0f);
  s.rollRate = toI16(rollRate, 10.0f);
  s.pitchRate = toI16(pitchRate, 10.0f);
  s.yawRate = toI16(yawRate, 10.0f);
  s.throttle = toI16(throttlePct, 100.0f);
  s.rollCorr = toI16(rollCorr, 100.0f);
  s.pitchCorr = toI16(pitchCorr, 100.0f);
  s.yawCorr = toI16(yawCorr, 100.0f);
  s.rollI = toI16(rollPID.iTerm(), 100.0f);
  s.pitchI = toI16(pitchPID.iTerm(), 100.0f);
  s.yawI = toI16(YAW_SIGN * YAW_KI * yawIntegral, 100.0f);
  for (int i = 0; i < 4; i++) s.motor[i] = motorSent[i];
  s.accelMilliG = (uint16_t)constrain(lastAccelG * 1000.0f, 0.0f, 65535.0f);
  s.linkAgeMs = (uint16_t)constrain(linkAgeMs, (int32_t)0, (int32_t)65535);
  s.flags = flags;

  portENTER_CRITICAL(&logMux);
  logBuf[logHead] = s;
  logHead = (logHead + 1) % LOG_SAMPLES;
  if (logCount < LOG_SAMPLES) logCount++;
  portEXIT_CRITICAL(&logMux);
}

uint32_t storedFlights() {
  portENTER_CRITICAL(&logMux);
  uint32_t n = flightsEnded < (uint32_t)LOG_FLIGHTS ? flightsEnded : (uint32_t)LOG_FLIGHTS;
  portEXIT_CRITICAL(&logMux);
  return n;
}

// j = 0 is the oldest flight still kept.
bool getFlight(uint32_t j, FlightSummary &out) {
  bool ok = false;
  portENTER_CRITICAL(&logMux);
  uint32_t n = flightsEnded < (uint32_t)LOG_FLIGHTS ? flightsEnded : (uint32_t)LOG_FLIGHTS;
  if (j < n) {
    out = flightLog[(flightsEnded - n + j) % LOG_FLIGHTS];
    ok = true;
  }
  portEXIT_CRITICAL(&logMux);
  return ok;
}

// k = 0 is the oldest sample still kept.
bool getSample(uint32_t k, LogSample &out) {
  bool ok = false;
  portENTER_CRITICAL(&logMux);
  if (k < logCount) {
    uint32_t oldest = (logHead + LOG_SAMPLES - logCount) % LOG_SAMPLES;
    out = logBuf[(oldest + k) % LOG_SAMPLES];
    ok = true;
  }
  portEXIT_CRITICAL(&logMux);
  return ok;
}

// The log as numbered lines, shared by the web page and the key d:
//   LOG_HEADER_LINES lines of settings (start with #)
//   one line per kept flight summary (start with #)
//   the CSV column names, then one line per sample.
int logLineCount() {
  portENTER_CRITICAL(&logMux);
  uint32_t samples = logCount;
  portEXIT_CRITICAL(&logMux);
  return LOG_HEADER_LINES + (int)storedFlights() + 1 + (int)samples;
}

// Writes line i (with its '\n') into buf. Returns its length.
int logLine(int i, char *buf, size_t size) {
  if (i == 0) {
    return clampLen(snprintf(buf, size,
        "# ESP32 quadcopter v1.3 flight log. Up %lu s. Last restart: %s. Flights since power-on: %lu.\n",
        (unsigned long)(millis() / 1000), resetReasonText(resetReason),
        (unsigned long)flightsEnded), size);
  }
  if (i == 1) {
    return clampLen(snprintf(buf, size,
        "# gains: roll P %.3f I %.3f D %.3f | pitch P %.3f I %.3f D %.3f | yaw P %.3f I %.3f | "
        "I limit %.1f%% above %.0f%% throttle | max correction %.1f%% (yaw %.1f%%)\n",
        ROLL_KP, ROLL_KI, ROLL_KD, PITCH_KP, PITCH_KI, PITCH_KD, YAW_KP, YAW_KI,
        I_LIMIT_PCT, I_ACTIVE_THROTTLE_PCT, MAX_CORRECTION_PCT, MAX_YAW_CORRECTION_PCT), size);
  }
  if (i == 2) {
    return clampLen(snprintf(buf, size,
        "# limits: idle DShot %u, throttle cap %.0f%%, motor max %.0f%%, tilt command %.0f deg, "
        "tilt stop %.0f deg | filter tau %.2f s (disarmed %.2f s) | log %lu per s, last %lu s\n",
        (unsigned)MOTOR_IDLE_DSHOT, THROTTLE_CAP_PCT, MOTOR_MAX_PCT, MAX_TILT_COMMAND, TILT_LIMIT,
        FILTER_TAU_S, FILTER_TAU_DISARMED_S, (unsigned long)LOG_RATE_HZ,
        (unsigned long)LOG_SECONDS), size);
  }
  if (i == 3) {
    return clampLen(snprintf(buf, size,
        "# calibration: level %s, roll %.2f pitch %.2f deg (IMU_MOUNT %d) | "
        "gyro bias X %.2f Y %.2f Z %.2f deg/s\n",
        levelCalSaved ? "saved" : "NOT SAVED", rollOffset, pitchOffset, IMU_MOUNT,
        gyroBiasX, gyroBiasY, gyroBiasZ), size);
  }
  i -= LOG_HEADER_LINES;

  int flights = (int)storedFlights();
  if (i < flights) {
    FlightSummary f;
    if (size < 4 || !getFlight((uint32_t)i, f)) return 0;
    buf[0] = '#';
    buf[1] = ' ';
    int n = formatSummary(f, buf + 2, size - 3);   // room left for '\n'
    buf[2 + n] = '\n';
    buf[3 + n] = '\0';
    return n + 3;
  }
  i -= flights;

  if (i == 0) {
    return clampLen(snprintf(buf, size,
        "flight,t_s,roll,pitch,roll_target,pitch_target,roll_rate,pitch_rate,yaw_rate,throttle,"
        "roll_corr,pitch_corr,yaw_corr,roll_i,pitch_i,yaw_i,m1,m2,m3,m4,acc_g,acc_used,mix_clip,"
        "corr_limit,link_age_ms\n"), size);
  }
  LogSample s;
  if (!getSample((uint32_t)(i - 1), s)) return 0;
  return clampLen(snprintf(buf, size,
      "%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
      "%u,%u,%u,%u,%.3f,%u,%u,%u,%u\n",
      (unsigned)s.flight, s.tMs / 1000.0f, s.roll / 100.0f, s.pitch / 100.0f,
      s.rollTarget / 100.0f, s.pitchTarget / 100.0f,
      s.rollRate / 10.0f, s.pitchRate / 10.0f, s.yawRate / 10.0f, s.throttle / 100.0f,
      s.rollCorr / 100.0f, s.pitchCorr / 100.0f, s.yawCorr / 100.0f,
      s.rollI / 100.0f, s.pitchI / 100.0f, s.yawI / 100.0f,
      (unsigned)s.motor[0], (unsigned)s.motor[1], (unsigned)s.motor[2], (unsigned)s.motor[3],
      s.accelMilliG / 1000.0f, (unsigned)(s.flags & 1), (unsigned)((s.flags >> 1) & 1),
      (unsigned)((s.flags >> 2) & 1), (unsigned)s.linkAgeMs), size);
}

// http://192.168.4.1/log (view) and /log.csv (download). Runs in the
// web task on core 0. Refused while armed. While it sends, the phone
// commands wait, so the drone cannot be armed during a download.
void handleLog(bool download) {
  if (droneArmed) {
    server.send(409, "text/plain", "The drone is armed. Stop the motors first, then reload this page.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  if (download) server.sendHeader("Content-Disposition", "attachment; filename=\"flight_log.csv\"");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, download ? "text/csv" : "text/plain", "");

  static char chunk[1460];   // one network packet
  char line[LOG_LINE_MAX];
  size_t used = 0;
  int total = logLineCount();
  for (int i = 0; i < total; i++) {
    int len = logLine(i, line, sizeof(line));
    if (len <= 0) continue;
    if (used + (size_t)len > sizeof(chunk)) {
      server.sendContent(chunk, used);
      used = 0;
    }
    memcpy(chunk + used, line, (size_t)len);
    used += (size_t)len;
  }
  if (used > 0) server.sendContent(chunk, used);
  server.sendContent("");   // end of the reply
}

// Key d / i: the log is printed a few lines per loop, only as many as
// fit in the Serial buffer, so the loop (and the DShot signal) never
// waits for the Serial Monitor.
int dumpNext = -1;   // next log line to print, -1 = not printing
int dumpEnd = 0;

void startDump(int first, int last) {
  if (armed) {
    Serial.println("Not while armed.");
    return;
  }
  dumpNext = first;
  dumpEnd = last;
}

void dumpStep() {
  if (dumpNext < 0) return;
  if (armed) {
    dumpNext = -1;
    logEvent("Log printing stopped: the drone was armed.");
    return;
  }
  char line[LOG_LINE_MAX];
  for (int k = 0; k < 4 && dumpNext < dumpEnd; k++) {
    if (Serial.availableForWrite() < (int)LOG_LINE_MAX) return;   // try again next loop
    int len = logLine(dumpNext, line, sizeof(line));
    if (len > 0) Serial.write((const uint8_t *)line, (size_t)len);
    dumpNext++;
  }
  if (dumpNext >= dumpEnd) {
    dumpNext = -1;
    Serial.println("# end");
  }
}


// =====================================================================
// 11. SERIAL MONITOR KEYS, BENCH TEST AND LEVEL CALIBRATION
// =====================================================================
void printHelp() {
  Serial.println();
  Serial.println("Keys (type, then press Enter):");
  Serial.println("  k        STOP everything");
  Serial.println("  1 2 3 4  spin ONE motor for 3 s   (PROPELLERS OFF!)");
  Serial.println("  a        spin ALL motors for 3 s  (PROPELLERS OFF!)");
  Serial.println("  + / -    bench test speed up / down");
  Serial.println("  c        level calibration (drone on a LEVEL surface, still)");
  Serial.println("  i        info: calibration, errors, last flights");
  Serial.println("  d        print the flight log (CSV)");
  Serial.println("  p        printing on / off");
  Serial.println("State in the printed line: ready = can arm, wait = hold still 1 s,");
  Serial.println("  nocal = no level calibration yet, cal = level calibration running.");
  Serial.printf("Bench test speed now: DShot %u\n", (unsigned)testValue);
}

// Level calibration: the next still window (section 4) is saved as level.
void startLevelCal(uint32_t nowMs) {
  if (armed) {
    logEvent("Level calibration: not while armed.");
    return;
  }
  if (testActive) {
    logEvent("Level calibration: not during a bench test.");
    return;
  }
  levelCalRunning = true;
  levelCalStartMs = nowMs;
  resetStillWindow();   // the new window starts now, not while the drone was being put down
  flightStatus = ST_CAL_RUNNING;
  logEvent("Level calibration started: drone on a LEVEL surface, keep it still...");
}

// Checks and saves a level calibration measured by stillWindowStep().
// Called at the END of the loop, after the DShot message was sent: a
// flash write can take tens of ms. Called earlier, that delay would
// trip the SENSOR_STALE_MS check in the same loop.
CalEvent finishLevelCal() {
  if (!levelMeasured) return CAL_NONE;
  levelMeasured = false;
  if (armed) return CAL_NONE;   // never change the level reference in flight
  if (fabsf(measuredRoll) > LEVEL_CAL_MAX_DEG || fabsf(measuredPitch) > LEVEL_CAL_MAX_DEG) {
    logEvent("Level calibration FAILED: the sensor reads roll %.1f  pitch %.1f deg (limit %.0f). "
             "Is the surface level? Is the sensor mounted flat?",
             measuredRoll, measuredPitch, LEVEL_CAL_MAX_DEG);
    return CAL_LEVEL_FAILED;
  }
  if (!saveLevelCalibration(measuredRoll, measuredPitch)) {
    logEvent("Level calibration FAILED: could not write to flash.");
    return CAL_LEVEL_FAILED;
  }
  logEvent("Level calibration saved: roll %.2f  pitch %.2f deg (before: %.2f  %.2f)",
           measuredRoll, measuredPitch, rollOffset, pitchOffset);
  rollOffset = measuredRoll;
  pitchOffset = measuredPitch;
  levelCalSaved = true;
  rollAngle = 0.0f;    // the drone stands on the surface that now means "level"
  pitchAngle = 0.0f;
  return CAL_LEVEL_SAVED;
}

void printInfo() {
  if (armed) {
    Serial.println("Not while armed.");
    return;
  }
  uint32_t nowMs = millis();
  Serial.println();
  Serial.printf("Level calibration: %s, roll %.2f  pitch %.2f deg (IMU_MOUNT %d)\n",
                levelCalSaved ? "saved" : "NONE (press LEVEL on the phone, or key c)",
                rollOffset, pitchOffset, IMU_MOUNT);
  if (gyroCalOk) {
    Serial.printf("Gyro bias: X %.2f  Y %.2f  Z %.2f deg/s, measured %.1f s ago\n",
                  gyroBiasX, gyroBiasY, gyroBiasZ, (nowMs - gyroCalMs) / 1000.0f);
  } else {
    Serial.println("Gyro bias: not measured yet (keep the drone still for 1 s)");
  }
  Serial.printf("Still windows: %lu still, %lu moved. Last one: movement %.2f deg/s (limit %.1f), %.3f g\n",
                (unsigned long)windowsStill, (unsigned long)windowsMoved,
                lastWindowSpread, MAX_GYRO_SPREAD_DPS, lastWindowG);
  Serial.printf("Angle now: roll %.2f  pitch %.2f deg\n", rollAngle, pitchAngle);
  Serial.printf("Errors since power-on: i2c %lu, late loops %lu, DShot %lu\n",
                (unsigned long)i2cErrors, (unsigned long)loopOverruns, (unsigned long)dshotErrors);
  Serial.printf("Last restart: %s. Up %lu s. Free memory %lu bytes.\n",
                resetReasonText(resetReason), (unsigned long)(nowMs / 1000),
                (unsigned long)ESP.getFreeHeap());
  uint32_t n = storedFlights();
  Serial.printf("Flights since power-on: %lu%s\n", (unsigned long)flightsEnded,
                n > 0 ? " (summaries below)" : "");
  startDump(LOG_HEADER_LINES, LOG_HEADER_LINES + (int)n);   // the summaries
}

void startTest(uint8_t mask) {
  if (armed) {
    Serial.println("Not while armed. Press STOP first.");
    return;
  }
  if (levelCalRunning) {
    Serial.println("Wait: the level calibration is running.");
    return;
  }
  if ((int32_t)(millis() - escReadyMs) < 0) {
    Serial.println("Wait: the ESC is still starting.");
    return;
  }
  testMask = mask;
  testActive = true;
  testEndMs = millis() + TEST_SPIN_MS;
  if (mask == 0x0F) {
    Serial.printf("ALL motors at DShot %u for 3 s.  PROPELLERS OFF!\n", (unsigned)testValue);
  } else {
    for (int i = 0; i < 4; i++) {
      if (mask & (1 << i)) {
        Serial.printf("Motor M%d at DShot %u for 3 s.  PROPELLERS OFF!\n", i + 1, (unsigned)testValue);
      }
    }
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    switch (c) {
      case 'k':
      case 'K':
        testActive = false;
        stopMotors(ST_STOPPED, "STOPPED from the Serial Monitor");
        break;
      case '1': case '2': case '3': case '4':
        startTest((uint8_t)(1 << (c - '1')));
        break;
      case 'a':
      case 'A':
        startTest(0x0F);
        break;
      case '+':
        testValue = (uint16_t)min((int)testValue + (int)TEST_STEP_DSHOT, (int)TEST_MAX_DSHOT);
        Serial.printf("Bench test speed: DShot %u\n", (unsigned)testValue);
        break;
      case '-':
        testValue = (uint16_t)max((int)testValue - (int)TEST_STEP_DSHOT, (int)TEST_START_DSHOT);
        Serial.printf("Bench test speed: DShot %u\n", (unsigned)testValue);
        break;
      case 'c':
      case 'C':
        startLevelCal(millis());
        break;
      case 'i':
      case 'I':
        printInfo();
        break;
      case 'd':
      case 'D':
        startDump(0, logLineCount());
        break;
      case 'p':
      case 'P':
        printOn = !printOn;
        break;
      case 'h':
      case 'H':
      case '?':
        printHelp();
        break;
      default:
        break;   // Enter, spaces and other keys are ignored
    }
  }
}


// =====================================================================
// 12. SETUP
// =====================================================================
void haltForever(const char *why) {
  Serial.println(why);
  Serial.println("Stopped. Fix the problem, then press the EN (reset) button.");
  while (true) delay(1000);   // no DShot messages are sent, so the ESC never arms
}

void setup() {
  // Keep the motor signal wires LOW from the very first moment.
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_PIN[i], OUTPUT);
    digitalWrite(MOTOR_PIN[i], LOW);
  }

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(500);
  resetReason = (int)esp_reset_reason();
  Serial.println();
  Serial.println("=== ESP32 quadcopter v1.3, DShot300 ===");
  Serial.println("PROPELLERS OFF for every bench test!");
  Serial.printf("ESP32 Arduino core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
  Serial.printf("Last restart: %s\n", resetReasonText(resetReason));
  Serial.printf("IMU_MOUNT = %d (0 front, 1 left, 2 right, 3 rear)\n", IMU_MOUNT);

  if (!setupDshot()) haltForever("ERROR: DShot (RMT) setup failed.");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);   // fast I2C
  Wire.setTimeOut(3);      // an I2C fault can block for at most ~3 ms
  if (!setupSensor()) haltForever("ERROR: sensor setup failed.");

  // No calibration wait here any more: the level calibration comes from
  // flash, and the gyro calibrates itself in the loop (section 4).
  loadLevelCalibration();
  resetStillWindow();
  Serial.println("Gyro calibration is automatic: put the drone down and keep it still for 1 s.");

  WiFi.mode(WIFI_AP);
  // channel 1, not hidden, at most ONE device may connect
  if (!WiFi.softAP(WIFI_NAME, WIFI_PASSWORD, 1, 0, 1)) {
    haltForever("ERROR: Wi-Fi could not start. Is the password 8+ characters?");
  }
  server.on("/", handleRoot);
  server.on("/log", []() { handleLog(false); });
  server.on("/log.csv", []() { handleLog(true); });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);
  xTaskCreatePinnedToCore(webTask, "web", 10000, NULL, 1, NULL, 0);

  Serial.println();
  Serial.print("Connect your phone to Wi-Fi \"");
  Serial.print(WIFI_NAME);
  Serial.println("\" (turn OFF mobile data).");
  Serial.print("Then open: http://");
  Serial.println(WiFi.softAPIP());
  Serial.print("Flight log after landing: http://");
  Serial.print(WiFi.softAPIP());
  Serial.println("/log");
  Serial.printf("Free memory: %lu bytes (the flight recorder uses %lu)\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)sizeof(logBuf));
  printHelp();

  // If loop() ever freezes for ~5 s, the ESP32 restarts. (The ESC
  // stops the motors much sooner, because the DShot messages stop.)
  enableLoopWDT();

  lastFreshUs = micros();
  lastRawChangeUs = micros();
  escReadyMs = millis() + ESC_STARTUP_MS;
}


// =====================================================================
// 13. MAIN LOOP (500 times per second)
// =====================================================================
void loop() {
  handleSerial();

  // Wait until it is time for the next cycle.
  static uint32_t previousUs = micros();
  static uint32_t lastPrintMs = 0;
  static uint32_t loopsSinceSample = 0;                 // flight recorder
  static uint32_t printLoops = 0, printAccelUsed = 0;   // "acc %" in the print
  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - previousUs;
  if (elapsedUs < LOOP_INTERVAL_US) return;
  previousUs = nowUs;
  if (elapsedUs > LOOP_INTERVAL_US + LOOP_INTERVAL_US / 2) loopOverruns++;
  float dt = elapsedUs / 1000000.0f;
  if (dt > 0.02f) dt = 0.02f;   // never skip a cycle: DShot must keep flowing

  // ---- A. Sensor ----
  ImuSample imu;
  ImuRead rr = readSensor(imu);
  if (rr == IMU_NEW) {
    float sensorDt = (nowUs - lastFreshUs) / 1000000.0f;
    if (sensorDt > 0.02f) sensorDt = 0.02f;
    lastFreshUs = nowUs;
    updateAttitude(imu, sensorDt, armed ? FILTER_TAU_S : FILTER_TAU_DISARMED_S);
    // Gyro (and level) calibration: only on the ground, motors off.
    if (!armed && !testActive) {
      stillWindowStep(imu, millis());
    } else {
      resetStillWindow();
    }
  } else if (rr == IMU_ERROR) {
    i2cErrors++;
  }
  // Short glitches are tolerated: the last values are kept for up to
  // SENSOR_STALE_MS. After that the motors stop and stay off.
  uint32_t checkUs = micros();
  bool sensorOk = (checkUs - lastFreshUs) < SENSOR_STALE_MS * 1000UL &&
                  (checkUs - lastRawChangeUs) < SENSOR_FROZEN_MS * 1000UL;
  if (!sensorOk && !sensorFault) {
    sensorFault = true;
    testActive = false;
    stopMotors(ST_SENSOR_FAULT, "SENSOR FAULT: no new sensor data. Motors stopped. Restart the drone.");
  }

  // ---- B. Phone: one consistent copy of the latest commands ----
  PhoneCommand cmd;
  portENTER_CRITICAL(&cmdMux);
  cmd = shared;
  shared.armRequest = false;    // each ARM / STOP / LEVEL press is used once
  shared.stopRequest = false;
  shared.calRequest = false;
  portEXIT_CRITICAL(&cmdMux);

  // millis() is read AFTER the copy, so cmd.lastMs can never be in the
  // "future" (this was a hidden bug in the old code).
  uint32_t nowMs = millis();
  int32_t linkAgeMs = (int32_t)(nowMs - cmd.lastMs);
  if (linkAgeMs < 0) linkAgeMs = 0;
  bool linkOk = cmd.connected && linkAgeMs < (int32_t)COMMAND_TIMEOUT_MS;
  bool newConnection = (cmd.connectionId != seenConnectionId);
  seenConnectionId = cmd.connectionId;

  // ---- C. Safety stops ----
  bool level = fabsf(rollAngle) < ARM_MAX_TILT && fabsf(pitchAngle) < ARM_MAX_TILT;
  bool tooTilted = fabsf(rollAngle) > TILT_LIMIT || fabsf(pitchAngle) > TILT_LIMIT;
  bool tooSpinning = fabsf(yawRate) > YAW_RATE_LIMIT;

  if (cmd.stopRequest) {
    testActive = false;
    stopMotors(ST_STOPPED, "STOP pressed on the phone");
  }
  if (armed && (!linkOk || newConnection)) {
    stopMotors(ST_LINK_LOST, "Link lost - motors stopped");
  }
  if (armed && tooTilted) {
    stopMotors(ST_TILT, "Tilt too big - motors stopped");
  }
  if (armed && tooSpinning) {
    stopMotors(ST_SPIN, "Spinning too fast - motors stopped");
  }

  // ---- D. Level calibration (phone LEVEL button or key c) ----
  // (The measured value is saved in section H, after the DShot message.)
  if (cmd.calRequest) startLevelCal(nowMs);
  if (levelCalRunning && (int32_t)(nowMs - levelCalStartMs) > (int32_t)LEVEL_CAL_TIMEOUT_MS) {
    levelCalRunning = false;
    flightStatus = ST_CAL_FAILED;
    logEvent("Level calibration FAILED: the drone was not still for 1 s "
             "(movement %.1f deg/s, limit %.1f; %.2f g).",
             lastWindowSpread, MAX_GYRO_SPREAD_DPS, lastWindowG);
  }

  // ---- E. Arming: one ARM press = one attempt, never "later" ----
  // The gyro bias must come from a still window that ended moments ago.
  bool gyroFresh = gyroCalOk && (int32_t)(nowMs - gyroCalMs) < (int32_t)GYRO_CAL_MAX_AGE_MS;
  if (cmd.armRequest && !armed) {
    if (sensorFault) {
      flightStatus = ST_SENSOR_FAULT;
    } else if (!linkOk) {
      // ignore: the press is too old to trust
    } else if (testActive) {
      flightStatus = ST_NO_ARM_TEST;
    } else if ((int32_t)(nowMs - escReadyMs) < 0) {
      flightStatus = ST_NO_ARM_ESC;
    } else if (levelCalRunning || levelMeasured) {
      flightStatus = ST_CAL_RUNNING;
    } else if (!levelCalSaved) {
      flightStatus = ST_NO_LEVEL_CAL;
    } else if (!gyroFresh) {
      flightStatus = ST_WAIT_STILL;
    } else if (cmd.throttle != 0) {
      flightStatus = ST_NO_ARM_THROTTLE;
    } else if (!level) {
      flightStatus = ST_NO_ARM_LEVEL;
    } else {
      armed = true;
      throttlePct = 0.0f;
      rollPID.reset();
      pitchPID.reset();
      yawIntegral = 0.0f;
      flightStatus = ST_ARMED;
      beginFlight(nowMs);
      logEvent("ARMED, flight %u. Angle roll %.1f pitch %.1f deg. Gyro bias X %.2f Y %.2f Z %.2f deg/s, "
               "measured %lu ms ago.", (unsigned)flightNumber, rollAngle, pitchAngle,
               gyroBiasX, gyroBiasY, gyroBiasZ, (unsigned long)(nowMs - gyroCalMs));
    }
    if (!armed && linkOk) {
      logEvent("ARM refused: %s", statusText(flightStatus));
      if (flightStatus == ST_WAIT_STILL) {
        logEvent("  gyro: %s, last window movement %.1f deg/s (limit %.1f), %.2f g",
                 gyroCalOk ? "calibration too old" : "never calibrated",
                 lastWindowSpread, MAX_GYRO_SPREAD_DPS, lastWindowG);
      }
    }
  }

  // ---- F. What the pilot wants ----
  float targetRoll = 0.0f, targetPitch = 0.0f, targetYawRate = 0.0f;
  if (armed) {
    targetRoll = cmd.roll * MAX_TILT_COMMAND / 100.0f;
    targetPitch = cmd.pitch * MAX_TILT_COMMAND / 100.0f;
    targetYawRate = -cmd.yaw * YAW_RATE_MAX / 100.0f;   // stick right = turn clockwise
    float throttleTarget = cmd.throttle * THROTTLE_CAP_PCT / 100.0f;
    float diff = throttleTarget - throttlePct;
    throttlePct += constrain(diff, -THROTTLE_RAMP_DOWN_PCT_S * dt, THROTTLE_RAMP_UP_PCT_S * dt);
  } else {
    throttlePct = 0.0f;
  }

  // ---- G. Balance (PID) and motor mixing ----
  uint16_t out[4] = {DSHOT_STOP, DSHOT_STOP, DSHOT_STOP, DSHOT_STOP};
  float rollCorr = 0.0f, pitchCorr = 0.0f, yawCorr = 0.0f;   // kept for the log
  bool corrLimited = false, mixClipped = false;

  if (armed && throttlePct > 0.0f) {
    bool iOn = throttlePct >= I_ACTIVE_THROTTLE_PCT;

    float rollWanted = ROLL_SIGN * rollPID.update(targetRoll, rollAngle, rollRate, dt, iOn);
    float pitchWanted = PITCH_SIGN * pitchPID.update(targetPitch, pitchAngle, pitchRate, dt, iOn);

    float yawError = targetYawRate - yawRate;
    if (iOn && YAW_KI > 0.0f) {
      yawIntegral += yawError * dt;
      float maxI = I_LIMIT_PCT / YAW_KI;
      yawIntegral = constrain(yawIntegral, -maxI, maxI);
    }
    float yawWanted = YAW_SIGN * (YAW_KP * yawError + YAW_KI * yawIntegral);

    rollCorr = constrain(rollWanted, -MAX_CORRECTION_PCT, MAX_CORRECTION_PCT);
    pitchCorr = constrain(pitchWanted, -MAX_CORRECTION_PCT, MAX_CORRECTION_PCT);
    yawCorr = constrain(yawWanted, -MAX_YAW_CORRECTION_PCT, MAX_YAW_CORRECTION_PCT);
    corrLimited = rollCorr != rollWanted || pitchCorr != pitchWanted || yawCorr != yawWanted;

    mixClipped = mixMotors(rollCorr, pitchCorr, yawCorr, out);
  } else {
    rollPID.reset();
    pitchPID.reset();
    yawIntegral = 0.0f;

    // Bench test (only when disarmed)
    if (testActive) {
      if (armed || (int32_t)(nowMs - testEndMs) >= 0) {
        testActive = false;
        Serial.println("Bench test finished - motors off.");
      } else {
        for (int i = 0; i < 4; i++) {
          out[i] = (testMask & (1 << i)) ? testValue : DSHOT_STOP;
        }
      }
    }
  }

  // ---- H. Send to the ESC: EVERY cycle, also when stopped ----
  sendDshot(out);

  // A measured level calibration is written to flash only now (see finishLevelCal).
  CalEvent calEvent = finishLevelCal();
  if (calEvent == CAL_LEVEL_SAVED) flightStatus = ST_CAL_DONE;
  if (calEvent == CAL_LEVEL_FAILED) flightStatus = ST_CAL_FAILED;

  if (!armed && flightStatus == ST_ARMED) flightStatus = ST_DISARMED;
  // Disarmed, and no event to report: tell the pilot whether ARM will work.
  if (!armed && (flightStatus == ST_DISARMED || flightStatus == ST_STOPPED ||
                 flightStatus == ST_READY || flightStatus == ST_WAIT_STILL ||
                 flightStatus == ST_NO_LEVEL_CAL)) {
    flightStatus = !levelCalSaved ? ST_NO_LEVEL_CAL : (gyroFresh ? ST_READY : ST_WAIT_STILL);
  }
  droneStatus = flightStatus;
  droneArmed = armed;

  // ---- I. Flight summary and flight recorder (only while armed) ----
  if (armed) {
    flightStatsStep(corrLimited, mixClipped, linkAgeMs);
    if (++loopsSinceSample >= LOG_EVERY_N_LOOPS) {
      loopsSinceSample = 0;
      uint8_t flags = (lastAccelUsed ? 1 : 0) | (mixClipped ? 2 : 0) | (corrLimited ? 4 : 0);
      recordSample(nowMs, targetRoll, targetPitch, rollCorr, pitchCorr, yawCorr, flags, linkAgeMs);
    }
  }

  // ---- J. Serial: log printing (keys d, i), then the line 5 times per second ----
  dumpStep();
  printLoops++;
  if (lastAccelUsed) printAccelUsed++;
  if (printOn && dumpNext < 0 && nowMs - lastPrintMs >= 200) {
    lastPrintMs = nowMs;
    const char *state = armed ? "ARMED" : levelCalRunning ? "cal  " : !levelCalSaved ? "nocal"
                      : gyroFresh ? "ready" : "wait ";
    // Roll / Pitch: angle (target). I: the I parts (roll pitch yaw). acc: share
    // of samples the angle filter used the accelerometer (low = vibration).
    Serial.printf("Roll %6.1f (%5.1f) | Pitch %6.1f (%5.1f) | Yaw %6.1f d/s | Thr %5.1f%% | "
                  "I %+5.2f %+5.2f %+5.2f | acc %3lu%% | %s | Link %s %4ld ms | M1-M4 %4u %4u %4u %4u | "
                  "i2c %lu late %lu dshot %lu\n",
                  rollAngle, targetRoll, pitchAngle, targetPitch, yawRate, throttlePct,
                  rollPID.iTerm(), pitchPID.iTerm(), YAW_SIGN * YAW_KI * yawIntegral,
                  (unsigned long)(printAccelUsed * 100 / printLoops), state,
                  linkOk ? "OK" : "--", (long)min(linkAgeMs, (int32_t)9999),
                  (unsigned)motorSent[0], (unsigned)motorSent[1],
                  (unsigned)motorSent[2], (unsigned)motorSent[3],
                  (unsigned long)i2cErrors, (unsigned long)loopOverruns,
                  (unsigned long)dshotErrors);
    printLoops = 0;
    printAccelUsed = 0;
  }
}