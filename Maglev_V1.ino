/*  Maglev control skeleton — INA219 (per-coil monitoring) + ADS1115 (thermistors/halls)
    This sketch supports two modes: MONITOR_MODE (INA219) and FAST_MODE (placeholder).
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <Adafruit_ADS1X15.h>
#include <IntervalTimer.h>

// ----------  pin mapping  ----------
#define COIL_N_H 23
#define COIL_N_L 19
#define COIL_SW_H 22
#define COIL_SW_L 18
#define COIL_SE_H 21
#define COIL_SE_L 17
#define COIL_C_H 20
#define COIL_C_L 16

#define DRIVER_EN_PIN 2
#define FAULT_PIN 3 // wire gate-driver FAULT to a digital interrupt-capable pin

// Thermistor pins for ADS1115 channels (mapping ads channels in code)
const int thermAdsIndex[4] = {0, 1, 2, 3}; // ADS channel 0..3 mapped to TempN..TempC

// Hall analog pins (mapped to ADS as well)
const int hallAdsIndex[3] = {0, 1, 2}; // remap as needed

// ---------- power and timing ----------
const float Vbus = 24.0f;   // set to bus voltage
const float dt_current = 0.0005f;  // desired inner loop dt (500 us) — only valid with FAST ADC
const float dt_current_monitor = 0.01f; // 10 ms monitor loop when using INA219 (safe default)

// ---------- select operation mode ----------
enum RunMode { MONITOR_MODE = 0, FAST_MODE = 1 };
RunMode runMode = MONITOR_MODE; // start in safe MONITOR_MODE

// ---------- INA219 objects (one per coil) ----------
Adafruit_INA219 ina_n(0x40);    // default address; can set unique addresses or use 4 different modules with addr pins set
Adafruit_INA219 ina_sw(0x41);
Adafruit_INA219 ina_se(0x44);
Adafruit_INA219 ina_c(0x45);
// NOTE: need to adjust addresses to match my boards; 

// ---------- ADS1115 for thermistors / halls ----------
Adafruit_ADS1115 ads; // default address 0x48

// ---------- coil abstraction ----------
const int coilHighPins[4] = { COIL_N_H, COIL_SW_H, COIL_SE_H, COIL_C_H };
const int coilLowPins[4]  = { COIL_N_L, COIL_SW_L, COIL_SE_L, COIL_C_L };
enum CoilIdx { COIL_N = 0, COIL_SW = 1, COIL_SE = 2, COIL_C = 3 };

// ---------- thermal policy params ----------
const float T_WARN = 60.0f;
const float T_FAULT = 80.0f;
const float T_RESTART = 45.0f;
volatile float global_current_scale = 1.0f;
enum ThermalState { THERMAL_OK = 0, THERMAL_THROTTLE, THERMAL_FAULT };
volatile ThermalState thermalState = THERMAL_OK;
const unsigned long TEMP_SAMPLE_MS = 250;
const unsigned long THERMAL_CHECK_MS = 250;
unsigned long lastTempMillis = 0, lastThermLogicMillis = 0;
int thermIndex = 0;
float thermC[4] = {25,25,25,25};

// ---------- current PI state ----------
volatile float I_meas[4] = {0,0,0,0};    // amps — in MONITOR_MODE filled by INA219 task (slow)
volatile float I_ref[4]  = {0,0,0,0};    // desired amps (outer loop writes amps)
float Iint[4] = {0,0,0,0};               // integrator

float Kp_i[4] = { 5.0f, 5.0f, 5.0f, 5.0f };
float Ki_i[4] = { 50.0f, 50.0f, 50.0f, 50.0f }; // lower integrator for monitor mode

const float I_hard_limit = 4.5f;
const float Umax = Vbus;

// ---------- timers ----------
IntervalTimer monitorTimer;  // used to poll INA219 in MONITOR_MODE
IntervalTimer fastTimer;     // used for fast ISR in FAST_MODE (placeholder)

// ---------- telemetry / CLI ----------
unsigned long lastCLIms = 0;
const unsigned long CLI_POLL_MS = 50;

// ---------- function prototypes ----------
void setCoilCommand(int coil, float command);
void setCoilDuty(int coil, float duty);
void pwmDisableAll();
void driverEnable(bool on);
void sampleThermistorADS();
void runThermalPolicy();
void monitorTask();           // INA219 polling (called by monitorTimer)
void fastCurrentISR();        // fast ISR (placeholder for FAST_MODE)
void updateCurrentPI_single_monitor(int coil); // current PI using latest I_meas (slow)
void updateCurrentPI_all_monitor();           // update current PI for monitor mode
void faultISR();              // immediate fault handler

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) yield();

  pinMode(DRIVER_EN_PIN, OUTPUT);
  pinMode(FAULT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAULT_PIN), faultISR, FALLING);

  analogWriteResolution(12);
  for (int i = 0; i < 4; ++i) {
    pinMode(coilHighPins[i], OUTPUT);
    pinMode(coilLowPins[i], OUTPUT);
    analogWrite(coilHighPins[i], 0);
    analogWrite(coilLowPins[i], 0);
    analogWriteFrequency(coilHighPins[i], 15000);
    analogWriteFrequency(coilLowPins[i], 15000);
  }
  driverEnable(false);

  // init I2C
  Wire.begin();

  // INA219 initialization 
  if (!ina_n.begin()) { Serial.println("INA N not found"); }
  if (!ina_sw.begin(0x41)) { Serial.println("INA SW not found"); } 
  if (!ina_se.begin(0x44)) { Serial.println("INA SE not found"); }
  if (!ina_c.begin(0x45)) { Serial.println("INA C not found"); }

  // ADS1115 init
  if (!ads.begin()) Serial.println("ADS1115 not found");

  // start monitor timer to poll INA219/ADC in MONITOR_MODE
  monitorTimer.begin(monitorTask, (int)(dt_current_monitor * 1e6)); // microseconds

  Serial.println("Ready. Starting in MONITOR_MODE (safe). Use CLI to change modes.");
  Serial.println("Commands: enable | disable | setA <idx> <amps> | mode fast|monitor | status | log");
}

// ---------- helper implementations ----------
inline float signf_custom(float x) {
  if (x > 0.0f) return 1.0f;
  if (x < 0.0f) return -1.0f;
  return 0.0f;
}

void driverEnable(bool on) {
  digitalWrite(DRIVER_EN_PIN, on ? HIGH : LOW);
}

void pwmDisableAll() {
  for (int i = 0; i < 4; ++i) {
    analogWrite(coilHighPins[i], 0);
    analogWrite(coilLowPins[i], 0);
  }
  driverEnable(false);
}

void setCoilCommand(int coil, float command) {
  if (coil < 0 || coil >= 4) return;
  if (isnan(command)) command = 0.0f;
  command = constrain(command, -1.0f, 1.0f);
  uint32_t pwm = (uint32_t)(fabsf(command) * (float)((1<<12)-1));
  if (pwm == 0) {
    analogWrite(coilHighPins[coil], 0);
    analogWrite(coilLowPins[coil], 0);
  } else if (command > 0) {
    analogWrite(coilHighPins[coil], pwm);
    analogWrite(coilLowPins[coil], 0);
  } else {
    analogWrite(coilHighPins[coil], 0);
    analogWrite(coilLowPins[coil], pwm);
  }
}

void setCoilDuty(int coil, float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  setCoilCommand(coil, duty);
}

// ---------- thermistor sampling via ADS1115 ----------
void sampleThermistorADS() {
  // read one thermistor at a time round-robin to save bus time
  int ch = thermIndex % 4;
  int16_t adc = ads.readADC_SingleEnded(ch); // raw counts (gain default)
  // convert adc to voltage: ADS1115 default PGA = +/-4.096V => 1LSB = 125uV for 16-bit? depends on gain.
  // Use ads.setGain(...) and calibrate. For now assume 0..4.096 mapping:
  float voltage = adc * 0.000125f; // adjust for your ads gain
  float Vpull = voltage; // if therm divider arranged with pullup to Vref; adapt accordingly
  // Convert to R and Steinhart similarly to earlier code (needs calibration)
  // Placeholder simple mapping:
  float R2 = (R1 * (4.096f / voltage - 1.0f)); //divider
  float logR2 = log(R2);
  float Tkelvin = 1.0f / (c1 + c2*logR2 + c3*logR2*logR2*logR2);
  thermC[ch] = Tkelvin - 273.15f;

  thermIndex = (thermIndex + 1) % 4;
}

// ---------- thermal policy ----------
void runThermalPolicy() {
  float Tmax = thermC[0];
  for (int i=1;i<4;i++) if (thermC[i] > Tmax) Tmax = thermC[i];
  switch (thermalState) {
    case THERMAL_OK:
      if (Tmax >= T_FAULT) {
        thermalState = THERMAL_FAULT;
        global_current_scale = 0.0f;
        pwmDisableAll();
        Serial.printf("[THERM] FAULT Tmax=%.1fC\n", Tmax);
      } else if (Tmax >= T_WARN) {
        thermalState = THERMAL_THROTTLE;
        Serial.printf("[THERM] WARN Tmax=%.1fC\n", Tmax);
      } else global_current_scale = 1.0f;
      break;
    case THERMAL_THROTTLE:
      if (Tmax >= T_FAULT) {
        thermalState = THERMAL_FAULT;
        global_current_scale = 0.0f;
        pwmDisableAll();
        Serial.printf("[THERM] ESCALATE Tmax=%.1fC\n", Tmax);
      } else if (Tmax < T_WARN) {
        thermalState = THERMAL_OK;
        global_current_scale = 1.0f;
        Serial.println("[THERM] cooled");
      } else {
        float span = T_FAULT - T_WARN;
        float frac = (Tmax - T_WARN) / max(0.001f, span);
        global_current_scale = constrain(1.0f - frac, 0.0f, 1.0f);
      }
      break;
    case THERMAL_FAULT:
      global_current_scale = 0.0f;
      // manual re-enable required
      break;
  }
}

// ---------- monitor task (INA219 + ADS sampling) ----------
void monitorTask() {
  // read INA219s (per-coil)
  float v, i, p;
  // coil N
  if (ina_n.getShuntVoltage_mV() || 1) { // dummy to avoid warning if not present
    i = ina_n.getCurrent_mA() / 1000.0f; // amps
    I_meas[COIL_N] = i;
  }
  // coil SW
  i = ina_sw.getCurrent_mA() / 1000.0f; I_meas[COIL_SW] = i;
  // coil SE
  i = ina_se.getCurrent_mA() / 1000.0f; I_meas[COIL_SE] = i;
  // coil C
  i = ina_c.getCurrent_mA() / 1000.0f; I_meas[COIL_C] = i;

  // read one thermistor per call
  sampleThermistorADS();

  // thermal policy periodic check (we run a light version here)
  unsigned long now = millis();
  if (now - lastThermLogicMillis >= THERMAL_CHECK_MS) {
    lastThermLogicMillis = now;
    runThermalPolicy();
  }
}

// ---------- current PI (monitor mode) ----------
inline float signf_c(float x) { return (x>0?1:(x<0?-1:0)); }
void updateCurrentPI_single_monitor(int coil) {
  // Use I_meas[] from INA219 (slow). This loop should be called at a safe, slow rate (e.g., 10-100 Hz)
  float meas = I_meas[coil];
  float ref  = I_ref[coil] * global_current_scale;
  if (fabs(meas) > I_hard_limit) { pwmDisableAll(); Serial.println("HARD limit"); return; }
  float e = ref - meas;
  float unsat = Kp_i[coil]*e + Ki_i[coil]*Iint[coil];
  float u_sat = constrain(unsat, -Umax, Umax);
  if (unsat == u_sat || (signf_c(unsat-u_sat) != signf_c(e))) {
    Iint[coil] += e * (dt_current_monitor); // note: integration uses monitor dt
  }
  float duty = u_sat / Vbus;
  setCoilDuty(coil, duty);
}
void updateCurrentPI_all_monitor() {
  for (int c=0;c<4;c++) updateCurrentPI_single_monitor(c);
}

// ---------- simple fast ISR placeholder ----------
void fastCurrentISR() {
  // This function is executed at high rate in FAST_MODE.
  // Replace the body with code that:
  //  - reads fast ADC (DMA buffer) for each coil's shunt on the MCU ADC
  //  - updates I_meas[] from those fast ADC values (amps)
  //  - runs updateCurrentPI_single using dt_current (fast)
  // For now, we keep it empty in MONITOR_MODE.
}

// ---------- immediate fault handler ----------
void faultISR() {
  Serial.println("FAULT pin triggered! Disabling outputs.");
  pwmDisableAll();
  thermalState = THERMAL_FAULT;
}

// ---------- CLI & main loop ----------
void printStatus() {
  Serial.println("-- STATUS --");
  Serial.print("Mode: "); Serial.println(runMode==MONITOR_MODE?"MONITOR":"FAST");
  Serial.print("ThermState: "); Serial.println((int)thermalState);
  Serial.print("Temps C: ");
  for (int i=0;i<4;i++) Serial.printf("%.1f ", thermC[i]);
  Serial.println();
  Serial.print("I_meas A: ");
  for (int i=0;i<4;i++) Serial.printf("%.3f ", I_meas[i]);
  Serial.println();
  Serial.print("I_ref A: ");
  for (int i=0;i<4;i++) Serial.printf("%.3f ", I_ref[i]);
  Serial.println("\n------------");
}

unsigned long lastCLI = 0;

// ---------- Config: ADC pins and conversion factors ----------
const int inaPins[4] = { A0, A1, A2, A3 }; // wire INA240 Vout -> these ADC pins
const float ADC_COUNTS_TO_VOLTS = 3.3f / 4095.0f; // 12-bit resolution

const float INA_GAIN = 50.0f;        // INA240 gain 50 V/V variant
const float R_SHUNT  = 0.05f;        // 50 mOhm shunt (ohms)

// Derived conversion factor: ADCcounts -> amps
const float AMPS_PER_COUNT = (ADC_COUNTS_TO_VOLTS) / (INA_GAIN * R_SHUNT); 
// Example: with 50mΩ and gain 50 -> ~0.000322 A/count

// ---------- Safe control params ----------
const float I_max_operational = 4.0f;   // A, for limit and CLI clamp
const float DUTY_MAX = 0.9f;            // don't go full 1.0 for bootstrapping safety
const float DUTY_MIN = -0.9f;
const unsigned long CTRL_SAMPLE_MS = 2; // 2 ms -> 500 Hz control loop (change later)

// ---------- Timing housekeeping ----------
unsigned long lastCtrlMs = 0;

// ---------- helper: read INA240 and update I_meas[] ----------
void sampleINA240() {
  for (int i = 0; i < 4; ++i) {
    int counts = analogRead(inaPins[i]);        // 0..4095
    float volts = counts * ADC_COUNTS_TO_VOLTS; // V
    float amps = volts / (INA_GAIN * R_SHUNT);  // I = Vout / (G*Rshunt)
    // Alternatively use AMPS_PER_COUNT * counts
    // float amps = counts * AMPS_PER_COUNT;
    noInterrupts();
    I_meas[i] = amps;
    interrupts();
  }
}

// ---------- Simple duty calculation from I_ref (open-loop estimate) ----------
float currentToDuty(float i_ref) {
  // Map desired amps to approximate duty. This mapping is necessarily approximate
  // because exact V->I depends on coil inductance, bus voltage, and PWM method.
  // Simple approach: assume linear mapping so that I_max_operational -> DUTY_MAX
  float duty = (i_ref / I_max_operational) * DUTY_MAX;
  duty = constrain(duty, DUTY_MIN, DUTY_MAX);
  return duty;
}

// ---------- Safe controller (called from loop()) ----------
void runSafeCurrentController() {
  unsigned long now = millis();
  if (now - lastCtrlMs < CTRL_SAMPLE_MS) return;
  lastCtrlMs = now;

  // 1) sample INA240s (blocking analogRead but quick at 4 channels)
  sampleINA240();

  // 2) apply thermal scaling & compute duty commands
  for (int c = 0; c < 4; ++c) {
    // scaled reference in amps
    float scaled_ref = I_ref[c] * global_current_scale;
    // compute simple duty
    float duty_cmd = currentToDuty(scaled_ref);

    // safety feedback: reduce duty if measured exceeds soft limit
    float measured = I_meas[c];
    if (measured > (I_max_operational * 0.95f)) {
      // proportional reduction to pull back quickly
      float over = measured - (I_max_operational * 0.95f);
      duty_cmd -= 0.2f * (over / I_max_operational); // tune the scale as needed
    }

    // write to coil
    setCoilDuty(c, duty_cmd);
  }
}

void loop() {
  unsigned long now = millis();

  runSafeCurrentController();

  
  // CLI polling
  if (now - lastCLI >= CLI_POLL_MS) {
    lastCLI = now;
    if (Serial.available()) {
      String cmd = Serial.readStringUntil('\n'); cmd.trim();
      if (cmd == "enable") {
        if (thermalState == THERMAL_FAULT) Serial.println("Cannot enable: thermal fault active");
        else { driverEnable(true); Serial.println("Driver enabled"); }
      } else if (cmd == "disable") { pwmDisableAll(); Serial.println("Driver disabled"); }
      else if (cmd.startsWith("setA ")) {
        int idx; float amps; int r = sscanf(cmd.c_str(), "setA %d %f", &idx, &amps);
        if (r==2 && idx>=0 && idx<4) { I_ref[idx] = constrain(amps, -I_hard_limit*0.9f, I_hard_limit*0.9f); Serial.printf("I_ref[%d]=%.3fA\n",idx,I_ref[idx]); }
      } else if (cmd == "status") { printStatus(); }
      else if (cmd == "mode fast") {
        // switch to FAST mode (WARNING: we do not currently have fast ADC & code in fastCurrentISR)
        runMode = FAST_MODE;
        monitorTimer.end();
        // start fastTimer with desired dt_current if implemented fastCurrentISR
        // fastTimer.begin(fastCurrentISR, (int)(dt_current*1e6));
        Serial.println("Switched to FAST mode. (Ensure fastCurrentISR implemented & ADC wired!)");
      } else if (cmd == "mode monitor") {
        // switch to MONITOR mode
        runMode = MONITOR_MODE;
        fastTimer.end();
        monitorTimer.begin(monitorTask, (int)(dt_current_monitor*1e6));
        Serial.println("Switched to MONITOR mode.");
      } else if (cmd == "log") {
        // quick dump for telemetry
        printStatus();
      } else Serial.println("Commands: enable | disable | setA <idx> <amps> | mode fast|monitor | status | log");
    }
  }

  // do nothing heavy in loop; monitorTimer handles polling
  yield();
}
