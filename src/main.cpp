#include <Arduino.h>

#define SENSOR_PIN 4
#define MOTOR_PIN  6
#define MOTOR_OFF  255

// ---- Sensor (MP3V5050V, Vout = Vs*(0.018*P + 0.94)) ----
const float SENSOR_VS = 3.3f;
const float MV_PER_MMHG = SENSOR_VS * 0.018f * 1000.0f / 7.50062f;  // ~7.92
float vAtmMv = 3100;                       // set by tare()

// ---- Limits / tuning ----
const float SET_MIN = 5, SET_MAX = 250;    // mmHg
const float OVER_VAC = 300;                // emergency cutoff
const float MIN_EFFORT = 60;               // lowest PWM effort where motor spins (tune)
const float RESTART_BAND = 5.0f;           // restart pump when vacuum falls this far below setpoint
const uint32_t DT_MS = 50;
float Kp = 2.5f, Ki = 0.8f, Kd = 0.15f;

float setpoint = 0, vac = 0, integ = 0, lastMeas = 0, dFilt = 0;
bool holding = false;                      // true = target reached, motor off

void setMotor(float e) {                   // effort 0..255, 0 = off
  e = constrain(e, 0.0f, 255.0f);
  analogWrite(MOTOR_PIN, MOTOR_OFF - (int)e);
}

float readMv() {
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(SENSOR_PIN);
  return s / 16.0f;
}

void tare() {                              // motor off, system vented
  setMotor(0); delay(300);
  float s = 0;
  for (int i = 0; i < 32; i++) { s += readMv(); delay(5); }
  vAtmMv = s / 32.0f;
  vac = 0; lastMeas = 0; integ = 0; dFilt = 0; holding = false;
  Serial.printf("Tare: %.0f mV\n", vAtmMv);
}

bool readVacuum() {                        // false on sensor fault
  float mv = readMv();
  if (mv < 40 || mv > 3250) return false;
  vac = 0.7f * vac + 0.3f * ((vAtmMv - mv) / MV_PER_MMHG);
  return true;
}

void setTargetMmHg(float mmHg) {
  setpoint = (mmHg <= 0) ? 0 : constrain(mmHg, SET_MIN, SET_MAX);
  integ = 0; dFilt = 0; lastMeas = vac; holding = false;
}

void pidStep() {
  const float dt = DT_MS / 1000.0f;

  if (!readVacuum()) { setMotor(0); integ = 0; Serial.println("SENSOR FAULT"); return; }
  if (setpoint == 0 || vac > OVER_VAC) { setMotor(0); integ = 0; return; }

  float err = setpoint - vac;

  // ---- reached target -> motor OFF and stay off ----
  if (!holding && vac >= setpoint) {
    holding = true;
    integ = 0; dFilt = 0;
  }
  // ---- leak: vacuum dropped below target by RESTART_BAND -> run PID again ----
  if (holding && vac < setpoint - RESTART_BAND) {
    holding = false;
    integ = 0; dFilt = 0; lastMeas = vac;
  }
  if (holding) {
    setMotor(0);
    lastMeas = vac;
    static uint32_t lp = 0;
    if (millis() - lp > 500) { lp = millis(); Serial.printf("HOLD set:%.0f meas:%.1f\n", setpoint, vac); }
    return;
  }

  // ---- pumping down: PID ----
  float dMeas = (vac - lastMeas) / dt;     // derivative on measurement
  lastMeas = vac;
  dFilt = 0.7f * dFilt + 0.3f * dMeas;

  float out = Kp * err + integ - Kd * dFilt;
  float sat = constrain(out, 0.0f, 255.0f);
  if (out == sat || (out > 255 && err < 0) || (out < 0 && err > 0))   // anti-windup
    integ += Ki * err * dt;
  integ = constrain(integ, 0.0f, 255.0f);

  float effort = (sat < 1) ? 0 : MIN_EFFORT + sat * (255 - MIN_EFFORT) / 255.0f;
  setMotor(effort);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.printf("RUN  set:%.0f meas:%.1f effort:%.0f\n", setpoint, vac, effort);
  }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(SENSOR_PIN, ADC_11db);
  pinMode(MOTOR_PIN, OUTPUT);
  setMotor(0);
  tare();
  Serial.println("Type mmHg (5-250) to set, 0 = off, t = re-tare");
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last >= DT_MS) { last += DT_MS; pidStep(); }

  if (Serial.available()) {
    String s = Serial.readStringUntil('\n'); s.trim();
    if (s == "t") { setpoint = 0; tare(); }
    else { setTargetMmHg(s.toFloat()); Serial.printf("Target = %.0f mmHg\n", setpoint); }
  }
}


/*

BUZZER 

#include <Arduino.h>

#define BUZZER_PIN  7

void setup()
{
    pinMode(BUZZER_PIN, OUTPUT);
}

void loop()
{
    tone(BUZZER_PIN, 500);  // Buzzer ON
    delay(1000);

    noTone(BUZZER_PIN);      // Buzzer OFF
    delay(1000);
}*/