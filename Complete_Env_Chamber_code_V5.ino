#include <PID_v2.h>
#include "AM2315C.h"
#include <Wire.h>
#include <AccelStepper.h>
#include <SSD1306AsciiWire.h>

#define SSD1306_ADDR  0x3C
#define OLED_MUX_CH   3

SSD1306AsciiWire oled;

// =========================
// FEATURE (1): enable/disable control modes here
// =========================
bool temperature_control = false;
bool humidity_control    = true;

//CHANGE THESE SETPOINTS
const float temp_setpoint = 25;      // C
const float humidity_setpoint = 30;  // %RH

// --- TCA9548A I2C mux ---
static constexpr uint8_t MUX_ADDR = 0x70;
void TCA9548A(uint8_t bus) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << bus);
  Wire.endTransmission();
}

// This is a clamping function
static inline long clamp(long v, long lo, long hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// temp controller related variables
const int relay_pin = 8;

// humidty controller related variables
const int direction_humid = 4;
const int step_humid = 3;
const int enable_humid = 2;

const int direction_dry = 7;
const int step_dry = 6;
const int enable_dry = 5;

// create stepper motor objects
AccelStepper stepperHumid(AccelStepper::DRIVER, step_humid, direction_humid);
AccelStepper stepperDry(AccelStepper::DRIVER, step_dry, direction_dry);

int humid_stepper_start_pos = 0;
int dry_stepper_start_pos = 0;

// Create AM2315C objects
AM2315C sensor0;
AM2315C sensor1;

// create temperature control PID:
double KpTemp, KiTemp, KdTemp;
const int WindowSize = 5000;
unsigned long windowStartTime;
PID_v2 myTempPID(0, 0, 0, PID::Direct);

// Stepper motor mechanics
const long min_Pos = -3100;
const long max_Pos = 16850;

// mechanical step constants
const long STEPS_PER_TURN = 3300;
const long EIGTH_TURN = STEPS_PER_TURN / 8;

// humidity PID config
double KpH = 10, KiH = .0015, KdH = 20;
const unsigned long humidity_PID_period = 500;  // control cadence
const int max_steps_per_tick = 120;             // clamp aggressiveness per tick
const int dead_band_steps = 5;                  // ignore tiny motions
const long MIN_MOVE_STEPS = 5;                  // if moving, at least 5 steps

// humidity control PID state
long humidTarget = 0;
long dryTarget = 0;

unsigned long lastPidMs = 0;
long lastDSteps = 0;
PID_v2 myHumidityPID(KpH, KiH, KdH, PID::Direct);

double dSteps = 0;

// steady state detector parameters & state
const double SS_BAND_RH = 2.0;          // ±2 %RH band around setpoint
const double SS_DELTA_RH = 1.5;         // ≤1.5 %RH change over window
const unsigned long SS_WIN = 45000UL;   // 45 s window
unsigned long ss_anchor_ms = 0;
double ss_anchor_h = 0.0;
bool ss_anchor_init = false;

// timer
unsigned long loopStartTime;
unsigned long previousMillis = 0;
const unsigned long interval = 5000;

// =========================
// FEATURE (2): "done" -> stop all control immediately, no homing
// =========================
bool controlsActive = true;

// humidity start tracking
bool humidControlStarted = false;

// non-blocking serial line buffer
static String serialLine;

static inline void stopAllControl() {
  controlsActive = false;
  digitalWrite(relay_pin, LOW);
  stepperHumid.stop();
  stepperDry.stop();
  stepperHumid.disableOutputs();
  stepperDry.disableOutputs();
  Serial.println("DONE received -> all control stopped.");
}

void setup() {
  // pinmodes
  pinMode(relay_pin, OUTPUT);
  pinMode(direction_humid, OUTPUT);
  pinMode(direction_dry, OUTPUT);
  pinMode(step_humid, OUTPUT);
  pinMode(step_dry, OUTPUT);
  pinMode(enable_humid, OUTPUT);
  pinMode(enable_dry, OUTPUT);

  // disable motors and relay immediately
  digitalWrite(relay_pin, LOW);
  digitalWrite(enable_humid, HIGH);
  digitalWrite(enable_dry, HIGH);
  digitalWrite(direction_humid, LOW);
  digitalWrite(direction_dry, LOW);
  digitalWrite(step_humid, LOW);
  digitalWrite(step_dry, LOW);

  Serial.begin(115200);
  Wire.begin();

  // =========================
  // FEATURE (1): wait for "start" before doing anything
  // =========================
  Serial.println("Type 'start' and press Enter to begin.");
  String startBuf = "";
  while (true) {
    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\n' || c == '\r') {
        startBuf.trim();
        startBuf.toLowerCase();
        if (startBuf == "start") goto begin_setup;
        startBuf = "";
      } else {
        startBuf += c;
      }
    }
  }
  begin_setup:

  Serial.println("SETUP START");

  // start positions based on humidity setpoint
  if (humidity_setpoint < 25) {
    humid_stepper_start_pos = 0;    dry_stepper_start_pos = -500;
  } else if (humidity_setpoint >= 25 && humidity_setpoint < 38) {
    humid_stepper_start_pos = 1600; dry_stepper_start_pos = -400;
  } else if (humidity_setpoint >= 38 && humidity_setpoint < 40) {
    humid_stepper_start_pos = 0;    dry_stepper_start_pos = 0;
  } else if (humidity_setpoint >= 40 && humidity_setpoint < 45) {
    humid_stepper_start_pos = 1600; dry_stepper_start_pos = 0;
  } else if (humidity_setpoint >= 45 && humidity_setpoint < 55) {
    humid_stepper_start_pos = 1600; dry_stepper_start_pos = -800;
  } else {
    humid_stepper_start_pos = 1600; dry_stepper_start_pos = -1200;
  }

  // steppers
  stepperHumid.setEnablePin(enable_humid);
  stepperHumid.setPinsInverted(false, false, true); // enable active-low
  stepperHumid.setMaxSpeed(1600);
  stepperHumid.setAcceleration(480);

  stepperDry.setEnablePin(enable_dry);
  stepperDry.setPinsInverted(false, false, true); // enable active-low
  stepperDry.setMaxSpeed(1600);
  stepperDry.setAcceleration(480);

  // move to start positions (blocking)
  stepperHumid.enableOutputs();
  stepperDry.enableOutputs();
  stepperHumid.runToNewPosition(humid_stepper_start_pos);
  stepperDry.runToNewPosition(dry_stepper_start_pos);

  // clear targets
  stepperHumid.moveTo(stepperHumid.currentPosition());
  stepperDry.moveTo(stepperDry.currentPosition());
  dryTarget = stepperDry.currentPosition();
  humidTarget = stepperHumid.currentPosition();

  stepperDry.disableOutputs();

  // temp PID gain schedule
  if (temp_setpoint <= 45) {
    KpTemp = 175; KiTemp = 0.2;  KdTemp = 1100;
  } else if (temp_setpoint > 45 && temp_setpoint <= 55) {
    KpTemp = 210; KiTemp = 0.26; KdTemp = 20;
  } else {
    KpTemp = 350; KiTemp = 0.39; KdTemp = 15;
  }
  myTempPID.SetTunings(KpTemp, KiTemp, KdTemp);

  // sensor0 on mux channel 7
  TCA9548A(7);
  sensor0.begin();

  windowStartTime = millis();

  // initial read
  TCA9548A(7);
  sensor0.read();
  float originalTemp0 = sensor0.getTemperature();
  float originalHumidity0 = sensor0.getHumidity();

  // start TempPID
  myTempPID.SetOutputLimits(0, WindowSize);
  myTempPID.SetSampleTime(1000);
  myTempPID.Start(originalTemp0, 0, temp_setpoint);

  // start Humidity PID
  myHumidityPID.Start(originalHumidity0, 0, humidity_setpoint);
  myHumidityPID.SetOutputLimits(-max_steps_per_tick, max_steps_per_tick);
  myHumidityPID.SetSampleTime(humidity_PID_period);

  // initialize SSD1306 on mux channel 3
  TCA9548A(OLED_MUX_CH);
  delay(50);
  oled.begin(&Adafruit128x64, SSD1306_ADDR);
  oled.setFont(System5x7);
  oled.set2X();
  oled.clear();
  oled.println("Init...");

  Serial.println("SETUP OVER");
}

void loop() {
  // execute stepper moves smoothly
  stepperHumid.run();
  stepperDry.run();

  // =========================
  // FEATURE (3): watch for "done" on Serial
  // =========================
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        serialLine.trim();
        String cmd = serialLine;
        cmd.toLowerCase();
        if (cmd == "done" && controlsActive) {
          stopAllControl();
        }
        serialLine = "";
      }
    } else {
      serialLine += c;
    }
  }

  // If controls are stopped, do nothing
  if (!controlsActive) return;

  static bool timerStarted = false;
  if (!timerStarted) {
    loopStartTime = millis();
    timerStarted = true;
  }

  unsigned long elapsed = millis() - loopStartTime;
  unsigned long currentMillis = millis();

  // read sensor0
  TCA9548A(7);
  sensor0.read();
  double sensor0_temp = sensor0.getTemperature();
  double sensor0_humidity = sensor0.getHumidity();

  const unsigned long now = millis();

  // temperature control
  double output = 0.0;
  if (temperature_control) {
    output = myTempPID.Run(sensor0_temp);

    if (now - windowStartTime > WindowSize) {
      windowStartTime += WindowSize;
    }
    digitalWrite(relay_pin, (output > (now - windowStartTime)) ? HIGH : LOW);
  } else {
    digitalWrite(relay_pin, LOW);
    output = 0.0;
  }

  // humidity control gating
  const bool humidDelaySatisfied = (!temperature_control) || (elapsed >= 120000UL);
  const bool humidShouldRun = (humidity_control && humidDelaySatisfied);

  if (!humidShouldRun) {
    dSteps = 0;
  }

  if (humidShouldRun) {
    if (!humidControlStarted) {
      myHumidityPID.Start(sensor0_humidity, 0, humidity_setpoint);
      lastPidMs = now;
      humidControlStarted = true;
    }

    if (now - lastPidMs >= humidity_PID_period) {
      lastPidMs = now;

      double dStepsDbl = myHumidityPID.Run(sensor0_humidity);
      dSteps = lround(dStepsDbl);

      if (labs((long)dSteps) < dead_band_steps) dSteps = 0;

      if (dSteps != 0 && labs((long)dSteps) < MIN_MOVE_STEPS) {
        dSteps = (dSteps > 0) ? MIN_MOVE_STEPS : -MIN_MOVE_STEPS;
      }

      const long curPos = stepperHumid.currentPosition();
      const bool atLower = (curPos <= min_Pos);
      const bool atUpper = (curPos >= max_Pos);
      if ((atLower && dSteps < 0) || (atUpper && dSteps > 0)) {
        dSteps = 0;
      }

      if (dSteps != 0) {
        humidTarget = clamp(humidTarget + (long)dSteps, min_Pos, max_Pos);
        stepperHumid.moveTo(humidTarget);
      }

      lastDSteps = (long)dSteps;
    }

    // steady-state nudger for DRY motor
    if (!ss_anchor_init) {
      ss_anchor_init = true;
      ss_anchor_ms = now;
      ss_anchor_h = sensor0_humidity;
    } else if (now - ss_anchor_ms >= SS_WIN) {
      double dh = fabs(sensor0_humidity - ss_anchor_h);
      double err = sensor0_humidity - humidity_setpoint;

      bool outside_band = (fabs(err) > SS_BAND_RH);
      bool steady = (dh <= SS_DELTA_RH);

      if (outside_band && steady) {
        long delta = (err > 0) ? +EIGTH_TURN : -EIGTH_TURN;

        long curD = stepperDry.currentPosition();
        dryTarget = clamp(curD + delta, min_Pos, max_Pos);

        stepperDry.enableOutputs();
        stepperDry.moveTo(dryTarget);
      }

      ss_anchor_ms = now;
      ss_anchor_h = sensor0_humidity;
    }
  }

  // =========================
  // FEATURE (2): simplified 1-line serial output
  // =========================
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;

    Serial.print("Temp: ");
    Serial.print(sensor0_temp, 1);
    Serial.print(" C (SP: ");
    Serial.print(temp_setpoint, 1);
    Serial.print(" C)  |  Humidity: ");
    Serial.print(sensor0_humidity, 1);
    Serial.print(" %RH (SP: ");
    Serial.print(humidity_setpoint, 1);
    Serial.println(" %RH)");

    // update SSD1306 display
    TCA9548A(OLED_MUX_CH);
    oled.clear();
    oled.set2X();
    oled.print("Temp:\n");
    oled.print(sensor0_temp, 1);
    oled.println(" C");
    oled.print("Humidity:\n");
    oled.print(sensor0_humidity, 1);
    oled.println(" %");

    // switch back to sensor mux channel
    TCA9548A(7);
  }
}
