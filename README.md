# SMART-HYBRID-INVERTER-USING-RENEWABLE-ENERGY-
Hybrid inverter system using solar &amp; wind sources with battery management and real-time power monitoring

#include <Arduino.h>
#include <Wire.h>
// If using I2C LCD (optional) uncomment and add library if available
//#include <LiquidCrystal_I2C.h>

// ------- USER CONFIGURATION / CALIBRATION -------
const bool USE_LCD = false; // set true if 16x2 I2C LCD connected
//LiquidCrystal_I2C lcd(0x27, 16, 2);

// ADC pins (example)
const int PV_V_PIN = 34;     // PV voltage sense (ADC1_CH6)
const int PV_I_PIN = 35;     // PV current sense (ACS712 or shunt via amplifier)
const int BAT_V_PIN = 32;    // Battery voltage sense
const int BAT_I_PIN = 33;    // Battery current sense

// PWM pins (ESP32 ledc)
const int MPPT_PWM_PIN = 25; // PWM to DC-DC buck converter (MPPT)
const int INV_A_PWM_PIN = 26; // Inverter half-bridge A
const int INV_B_PWM_PIN = 27; // Inverter half-bridge B

// Relay / contactor pins
const int RELAY_GRID_CONTACTOR = 13;
const int RELAY_INVERTER_CONTACTOR = 12;
const int RELAY_CHARGER_CONTACTOR = 14;

// ADC scaling/calibration (must be set for your sensors)
const float ADC_MAX_V = 3.3;      // ADC full scale voltage
const int ADC_RES = 4095;         // 12-bit ADC on ESP32
// Voltage divider and sensor gains (example values) - change to match your hardware
const float PV_V_DIV = 11.0;      // if you divide PV by 11
const float BAT_V_DIV = 5.0;      // if battery divider is 5
const float CURRENT_SENSE_SCALE = 30.0; // For ACS712-30A, mV/A or compute appropriately (example)

// Battery parameters
const float BATTERY_NOMINAL_V = 12.0; // nominal battery voltage
const float BATTERY_FLOAT_V = 13.6;   // float voltage (for lead-acid)
const float BATTERY_CC_CURRENT = 10.0; // charge current limit (A)
const float BATTERY_CUTOUT_V = 10.5;   // deep discharge cutout voltage

// MPPT parameters
const float MPPT_STEP = 0.0025;   // perturb step (duty fraction)
const float MPPT_MIN_DUTY = 0.05;
const float MPPT_MAX_DUTY = 0.95;
const unsigned long MPPT_INTERVAL_MS = 1000; // how often MPPT updates (ms)

// Inverter/Sine PWM parameters
const int SINE_SAMPLES = 256;     // resolution of waveform
const int AC_FREQ = 50;           // output AC frequency in Hz (50 or 60)
const int CARRIER_FREQ = 20000;   // PWM carrier frequency in Hz (20kHz typical)
const int INV_LEDC_RESOLUTION = 10; // bits for ledc duty (0-1023)
const int INV_LEDC_MAX = (1 << INV_LEDC_RESOLUTION) - 1;

// Derived for sine output
const unsigned long SAMPLE_RATE = (unsigned long)SINE_SAMPLES * AC_FREQ; // updates per second
const unsigned long SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE; // microseconds per update

// Telemetry / serial update period
const unsigned long TELEMETRY_INTERVAL_MS = 2000;

// ------- GLOBALS -------
volatile bool sineUpdateFlag = false;

// MPPT state
float mpptDuty = 0.5;    // initial duty (0..1)
float lastPVVoltage = 0.0;
float lastPVCurrent = 0.0;
float lastPower = 0.0;
int mpptDirection = 1; // +1 or -1 for perturb direction
unsigned long lastMpptTime = 0;

// inverter sine table
uint16_t sineTable[SINE_SAMPLES]; // holds duty values scaled to INV_LEDC_MAX
volatile int sineIndex = 0;

// telemetry
unsigned long lastTelemetryTime = 0;

// helper timers
hw_timer_t *sineTimer = NULL; // hardware timer used to trigger sample updates

// ------- FUNCTION DECLS -------
float readVoltage(int pin, float v_divider);
float readCurrent(int pin, float scale);
void setupMPPTPWM();
void setMPPTDuty(float duty); // duty 0..1
void mpptStep();
void setupInverterPWM();
void generateSineTable(float vPeakFraction = 0.9);
void IRAM_ATTR onSineTimer(); // ISR
void inverterUpdate(); // update pwm duty from sine table
void chargerControl(float batteryV, float batteryI);
void updateATS(float batteryV);
void printTelemetry(float pvV, float pvI, float batV, float batI, float gridPresent);
float readPVPower();

// ------- SETUP -------
void setup() {
  Serial.begin(115200);
  delay(100);

  pinMode(RELAY_GRID_CONTACTOR, OUTPUT);
  pinMode(RELAY_INVERTER_CONTACTOR, OUTPUT);
  pinMode(RELAY_CHARGER_CONTACTOR, OUTPUT);

  // default safe states
  digitalWrite(RELAY_GRID_CONTACTOR, LOW);
  digitalWrite(RELAY_INVERTER_CONTACTOR, LOW);
  digitalWrite(RELAY_CHARGER_CONTACTOR, LOW);

  // ADC pins
  analogReadResolution(12); // 12-bit ADC

  setupMPPTPWM();
  setupInverterPWM();

  generateSineTable(); // fill sine table

  // setup hardware timer to fire at SAMPLE_RATE
  // use timer 0, prescaler 80 => 1 tick = 1us at 80MHz APB
  sineTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(sineTimer, &onSineTimer, true);
  timerAlarmWrite(sineTimer, SAMPLE_PERIOD_US, true);
  timerAlarmEnable(sineTimer);

  lastMpptTime = millis();
  lastTelemetryTime = millis();

  Serial.println("Smart Hybrid Inverter prototype started.");
  if (USE_LCD) {
    //lcd.init();
    //lcd.backlight();
    //lcd.print("Smart Inverter");
  }
}

// ------- MAIN LOOP -------
void loop() {
  unsigned long now = millis();

  // read sensors
  float pvV = readVoltage(PV_V_PIN, PV_V_DIV);
  float pvI = readCurrent(PV_I_PIN, CURRENT_SENSE_SCALE);
  float batV = readVoltage(BAT_V_PIN, BAT_V_DIV);
  float batI = readCurrent(BAT_I_PIN, CURRENT_SENSE_SCALE);

  // MPPT update every MPPT_INTERVAL_MS
  if (now - lastMpptTime >= MPPT_INTERVAL_MS) {
    mpptStep();
    lastMpptTime = now;
  }

  // charger control (CC/CV)
  chargerControl(batV, batI);

  // ATS / grid-inverter switching logic (simplified)
  updateATS(batV);

  // telemetry print
  if (now - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    float gridPresent = 0.0; // placeholder (if you implement grid sensing)
    printTelemetry(pvV, pvI, batV, batI, gridPresent);
    lastTelemetryTime = now;
  }

  // inverter sine updates triggered in ISR via sineUpdateFlag
  if (sineUpdateFlag) {
    inverterUpdate();
    sineUpdateFlag = false;
  }

  // short delay to reduce busy loop
  delay(5);
}

// ------- SENSOR READ HELPERS -------
// Reads analog voltage and scales by divider
float readVoltage(int pin, float v_divider) {
  int raw = analogRead(pin);
  float v = (raw * ADC_MAX_V / ADC_RES) * v_divider;
  return v;
}

// Reads current sensor and scales to amps.
// This function assumes a sensor that outputs 0V at 0A (not true for ACS712).
// For ACS712, you'll typically need to subtract Vcc/2 offset etc. Adjust accordingly.
float readCurrent(int pin, float scale) {
  int raw = analogRead(pin);
  float vsense = (raw * ADC_MAX_V / ADC_RES);
  // Example for ACS712: output = Vcc/2 + (I * sensitivity)
  // If you use ACS712-30A (sensitivity approx 66 mV/A), and Vcc=5V then offset ~2.5V
  // Adjust the formula to match your wiring. Here we assume sensor already produces mV/A scaling.
  // For prototype: we return approximate value:
  float amps = vsense * scale; // user must calibrate
  return amps;
}

// ------- MPPT (Perturb & Observe) -------
void setupMPPTPWM() {
  // Setup ledc channel for MPPT PWM
  const int channel = 0;
  const int freq = 10000; // 10kHz for buck control (adjust for your buck)
  ledcSetup(channel, freq, 10); // resolution 10 bits
  ledcAttachPin(MPPT_PWM_PIN, channel);
  setMPPTDuty(mpptDuty);
}

void setMPPTDuty(float duty) {
  if (duty < MPPT_MIN_DUTY) duty = MPPT_MIN_DUTY;
  if (duty > MPPT_MAX_DUTY) duty = MPPT_MAX_DUTY;
  mpptDuty = duty;
  int dutyVal = (int)(duty * ((1 << 10) - 1)); // 10-bit
  ledcWrite(0, dutyVal);
}

// Single MPPT step using P&O
void mpptStep() {
  float pvV = readVoltage(PV_V_PIN, PV_V_DIV);
  float pvI = readCurrent(PV_I_PIN, CURRENT_SENSE_SCALE);
  float power = pvV * pvI;

  // if initial reading, initialize
  if (lastPower <= 0.0001) {
    lastPVVoltage = pvV;
    lastPVCurrent = pvI;
    lastPower = power;
    return;
  }

  // Compare power change to decide direction
  float dP = power - lastPower;

  if (dP > 0) {
    // power increased - keep direction
    // no change needed to direction
  } else {
    // power decreased -> reverse direction
    mpptDirection *= -1;
  }

  // apply perturbation
  float newDuty = mpptDuty + mpptDirection * MPPT_STEP;
  if (newDuty < MPPT_MIN_DUTY) newDuty = MPPT_MIN_DUTY;
  if (newDuty > MPPT_MAX_DUTY) newDuty = MPPT_MAX_DUTY;
  setMPPTDuty(newDuty);

  // save for next iteration
  lastPVVoltage = pvV;
  lastPVCurrent = pvI;
  lastPower = power;
}

// ------- CHARGER CONTROL (CC/CV) -------
void chargerControl(float batteryV, float batteryI) {
  // Simple CC/CV state machine:
  // If batteryV < float and current < CC -> enable charger (relay)
  // If batteryV >= float -> disable charger (float reached)
  // If batteryV < cutout -> stop inverter/disconnect load (danger)

  static enum {CHG_OFF, CHG_CC, CHG_FLOAT} chgState = CHG_OFF;

  switch (chgState) {
    case CHG_OFF:
      if (batteryV < BATTERY_FLOAT_V && batteryI < BATTERY_CC_CURRENT) {
        // enable charger hardware (turn on buck or close relay)
        digitalWrite(RELAY_CHARGER_CONTACTOR, HIGH);
        chgState = CHG_CC;
      }
      break;
    case CHG_CC:
      // If battery reaches float voltage -> CV stage
      if (batteryV >= BATTERY_FLOAT_V) {
        // switch to float
        digitalWrite(RELAY_CHARGER_CONTACTOR, LOW); // as example: stop heavy charging
        chgState = CHG_FLOAT;
      } else {
        // optionally adjust MPPT duty to limit charging current if batteryI > CC
        if (batteryI > BATTERY_CC_CURRENT) {
          // reduce MPPT slightly to limit charging current
          setMPPTDuty(mpptDuty - 0.01);
        }
      }
      break;
    case CHG_FLOAT:
      // keep float - you might pulse charge or maintain small current
      if (batteryV < (BATTERY_FLOAT_V - 0.5)) {
        // battery fell, re-enable charging
        digitalWrite(RELAY_CHARGER_CONTACTOR, HIGH);
        chgState = CHG_CC;
      }
      break;
  }

  // Battery low protection
  if (batteryV < BATTERY_CUTOUT_V) {
    // disable inverter and load
    digitalWrite(RELAY_INVERTER_CONTACTOR, LOW);
    // open grid contactor for safety
    digitalWrite(RELAY_GRID_CONTACTOR, LOW);
    // optional: signal alarm
  }
}

// ------- ATS and Load Management -------
void updateATS(float batteryV) {
  // Simplified logic:
  // If grid present (not implemented here), prefer grid and keep inverter off.
  // If grid absent and battery above threshold, enable inverter and close inverter contactor.
  // If battery low, disconnect inverter.

  bool gridPresent = false; // you must implement grid sensing (voltage detector)
  const float BATTERY_START_INVERT = 12.0; // allow inverter when V > threshold

  if (gridPresent) {
    // use grid -> close grid contactor, open inverter contactor
    digitalWrite(RELAY_GRID_CONTACTOR, HIGH);
    digitalWrite(RELAY_INVERTER_CONTACTOR, LOW);
  } else {
    // grid absent -> run inverter if battery sufficient
    digitalWrite(RELAY_GRID_CONTACTOR, LOW);
    if (batteryV > BATTERY_START_INVERT) {
      digitalWrite(RELAY_INVERTER_CONTACTOR, HIGH);
    } else {
      digitalWrite(RELAY_INVERTER_CONTACTOR, LOW);
    }
  }
}

// ------- INVERTER / SINE PWM SETUP -------
void setupInverterPWM() {
  // Setup two ledc channels for half-bridges
  const int chA = 1;
  const int chB = 2;

  ledcSetup(chA, CARRIER_FREQ, INV_LEDC_RESOLUTION);
  ledcSetup(chB, CARRIER_FREQ, INV_LEDC_RESOLUTION);

  ledcAttachPin(INV_A_PWM_PIN, chA);
  ledcAttachPin(INV_B_PWM_PIN, chB);

  // start with zero
  ledcWrite(chA, 0);
  ledcWrite(chB, 0);
}

void generateSineTable(float vPeakFraction) {
  // Generate a sine table mapped to PWM duty (0..INV_LEDC_MAX)
  // vPeakFraction scales amplitude relative to full scale (to keep headroom)
  for (int i = 0; i < SINE_SAMPLES; ++i) {
    float angle = 2.0 * PI * (float)i / (float)SINE_SAMPLES;
    float samp = sin(angle); // -1..1
    // convert to unipolar duty for half-bridge push-pull (A = (s+1)/2)
    float unip = (samp + 1.0) / 2.0;
    float duty = unip * vPeakFraction * INV_LEDC_MAX;
    // safety clamp
    if (duty < 0) duty = 0;
    if (duty > INV_LEDC_MAX) duty = INV_LEDC_MAX;
    sineTable[i] = (uint16_t)duty;
  }
}

// Timer ISR triggers update flag
void IRAM_ATTR onSineTimer() {
  sineUpdateFlag = true;
}

// Called from loop when sineUpdateFlag set
void inverterUpdate() {
  // write complementary outputs using two ledc channels
  // for a simple push-pull: chA gets sineTable[i], chB gets inverse (INV_LEDC_MAX - sine)
  const int chA = 1;
  const int chB = 2;

  uint16_t dutyA = sineTable[sineIndex];
  uint16_t dutyB = INV_LEDC_MAX - dutyA;

  ledcWrite(chA, dutyA);
  ledcWrite(chB, dutyB);

  // next sample
  sineIndex++;
  if (sineIndex >= SINE_SAMPLES) sineIndex = 0;
}

// ------- TELEMETRY -------
void printTelemetry(float pvV, float pvI, float batV, float batI, float gridPresent) {
  float pvP = pvV * pvI;
  Serial.printf("PV: %.2f V, %.2f A, %.2f W | BAT: %.2f V, %.2f A | MPPT duty: %.3f\n",
                pvV, pvI, pvP, batV, batI, mpptDuty);
  // optional LCD printing
  if (USE_LCD) {
    //lcd.clear();
    //lcd.setCursor(0,0);
    //lcd.printf("PV:%.1fV B:%.1fV", pvV, batV); // many LiquidCrystal_I2C don't support printf
  }
}

// Optional helper: measure PV power averaged
float readPVPower() {
  float pvV = readVoltage(PV_V_PIN, PV_V_DIV);
  float pvI = readCurrent(PV_I_PIN, CURRENT_SENSE_SCALE);
  return pvV * pvI;
}
