
#include <Arduino.h>

// ==========================================
// PIN CONFIGURATION
// ==========================================

#define PD_PIN       4
#define OPPD_PIN     5
#define BUZZ_PIN     8
#define MOTOR_PIN_1  1   // Vacuum motor - PWM
#define MOTOR_PIN_2  2   // Fluid pump - ON/OFF

// ==========================================
// PRESSURE SENSOR CONFIGURATION
// ==========================================

const float SENSOR_SUPPLY = 3.0f;
const float KPA_TO_MMHG = 7.50062f;
const int SAMPLES = 16;

// ==========================================
// PID CONFIGURATION
// ==========================================

float Kp = 0.5f;
float Ki = 0.1f;
float Kd = 0.0f;

float setpoint = 0.0f;
float integral = 0.0f;
float previousError = 0.0f;

const float deadband = 2.0f;

const unsigned long PID_INTERVAL = 400;
unsigned long previousMillis = 0;

bool pidEnabled = false;
bool pumpRequested = false;

#define MOTOR_PWM_OFF 255

// ==========================================
// ADC VOLTAGE READING
// ==========================================

float readVoltage(int pin)
{
    uint32_t total = 0;

    for (int i = 0; i < SAMPLES; i++)
    {
        total += analogReadMilliVolts(pin);
    }

    return (total / (float)SAMPLES) / 1000.0f;
}

// ==========================================
// PRESSURE CONVERSION
// ==========================================

float voltageToMMHg(float voltage)
{
    return ((voltage / SENSOR_SUPPLY) - 0.94f)
           / 0.018f * KPA_TO_MMHG;
}

float readPressure()
{
    // Positive vacuum magnitude in mmHg
    return -voltageToMMHg(readVoltage(PD_PIN));
}

// ==========================================
// PRESSURE SENSOR TEST
// ==========================================

void Pressure_Test()
{
    float pdVoltage = readVoltage(PD_PIN);
    float oppdVoltage = readVoltage(OPPD_PIN);

    float pdPressure = voltageToMMHg(pdVoltage);
    float oppdPressure = voltageToMMHg(oppdVoltage);

    Serial.println();
    Serial.println("========== PRESSURE TEST ==========");

    Serial.printf("PD Voltage    : %.3f V\n", pdVoltage);
    Serial.printf("OPPD Voltage  : %.3f V\n", oppdVoltage);

    Serial.printf("PD Pressure   : %.2f mmHg\n", pdPressure);
    Serial.printf("OPPD Pressure : %.2f mmHg\n", oppdPressure);

    Serial.printf("PD Vacuum     : %.2f mmHg\n", -pdPressure);
    Serial.printf("OPPD Vacuum   : %.2f mmHg\n", -oppdPressure);

    Serial.printf("Voltage Diff  : %.2f mV\n",
                  fabsf(pdVoltage - oppdVoltage) * 1000);

    Serial.printf("Pressure Diff : %.2f mmHg\n",
                  fabsf(pdPressure - oppdPressure));

    if (pdVoltage > 2.5f)
    {
        Serial.println("WARNING: Op-amp input limitation");
    }

    Serial.println("===================================");
}

// ==========================================
// BUZZER CONTROL
// ==========================================

void Buzzer_ON()
{
    digitalWrite(BUZZ_PIN, HIGH);
    Serial.println("[BUZZER] ON");
}

void Buzzer_OFF()
{
    digitalWrite(BUZZ_PIN, LOW);
    Serial.println("[BUZZER] OFF");
}

// ==========================================
// MOTOR OUTPUT INTERLOCK
// ==========================================

void Motor1_Write(int pwm)
{
    // Report requested PWM for bench verification.
    // Physical vacuum motor remains OFF.
    analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);

    Serial.printf("Requested PWM : %d\n", pwm);
}

void Motor2_Write(bool state)
{
    // Physical fluid pump remains OFF.
    digitalWrite(MOTOR_PIN_2, LOW);

    Serial.printf("Pump request  : %s\n",
                  state ? "ON" : "OFF");
}

// ==========================================
// FLUID PUMP CONTROL
// ==========================================

void Pump_ON()
{
    pumpRequested = true;
    Motor2_Write(true);

    Serial.println("[MOTOR 2] ON request - bench interlock");
}

void Pump_OFF()
{
    pumpRequested = false;
    Motor2_Write(false);

    Serial.println("[MOTOR 2] OFF");
}

// ==========================================
// PID STOP
// ==========================================

void PID_Stop()
{
    pidEnabled = false;

    integral = 0.0f;
    previousError = 0.0f;

    Motor1_Write(MOTOR_PWM_OFF);

    Serial.println("[PID] STOPPED");
}

// ==========================================
// PID START
// ==========================================

void PID_Start(float target)
{
    // Setpoint range for calculation testing
    if (!isfinite(target) || target < 5 || target > 250)
    {
        Serial.println("Invalid setpoint");
        return;
    }

    setpoint = target;

    integral = 0.0f;
    previousError = setpoint - readPressure();

    previousMillis = millis();
    pidEnabled = true;

    Serial.printf("[PID] Target: %.2f mmHg\n", setpoint);
}

// ==========================================
// PID CONTROLLER
// ==========================================

void PID_Update()
{
    if (!pidEnabled)
        return;

    unsigned long now = millis();

    if (now - previousMillis < PID_INTERVAL)
        return;

    float dt = (now - previousMillis) / 1000.0f;
    previousMillis = now;

    float currentPressure = readPressure();

    // Check nominal sensor range
    if (!isfinite(currentPressure) ||
        currentPressure < -10.0f ||
        currentPressure > 375.03f)
    {
        Serial.println("[FAULT] Invalid pressure reading");
        PID_Stop();
        return;
    }

    float error = setpoint - currentPressure;

    int motorPWM = MOTOR_PWM_OFF;
    float controlSignal = 0.0f;

    if (error > deadband)
    {
        // Proportional term
        float P = Kp * error;

        // Integral term with anti-windup
        integral += error * dt;
        integral = constrain(integral, 0.0f, 1000.0f);

        float I = Ki * integral;

        // Derivative term
        float D = Kd * (error - previousError) / dt;

        // PID output
        controlSignal = P + I + D;

        controlSignal = constrain(
            controlSignal, 0.0f, 255.0f
        );

        // Active-low PWM
        motorPWM = 255 - (int)controlSignal;
    }
    else
    {
        // Target reached or exceeded
        motorPWM = MOTOR_PWM_OFF;
        integral = 0.0f;
    }

    previousError = error;

    Serial.println();
    Serial.println("========== PID TEST ==========");

    Serial.printf("Setpoint      : %.2f mmHg\n", setpoint);
    Serial.printf("Actual        : %.2f mmHg\n", currentPressure);
    Serial.printf("Error         : %.2f mmHg\n", error);
    Serial.printf("PID Output    : %.2f\n", controlSignal);

    Motor1_Write(motorPWM);

    Serial.printf("Requested Duty: %.1f %%\n",
                  (255 - motorPWM) * 100.0f / 255.0f);

    Serial.println("==============================");
}

// ==========================================
// STOP ALL OUTPUTS
// ==========================================

void Stop_All()
{
    PID_Stop();
    Pump_OFF();
    Buzzer_OFF();

    Serial.println("[SYSTEM] ALL OUTPUTS OFF");
}

// ==========================================
// COMMAND MENU
// ==========================================

void Print_Help()
{
    Serial.println();
    Serial.println("======= AVAILABLE COMMANDS =======");

    Serial.println("P       - Pressure Sensor Test");
    Serial.println("BON     - Buzzer ON");
    Serial.println("BOFF    - Buzzer OFF");
    Serial.println("M2ON    - Fluid Pump ON Request");
    Serial.println("M2OFF   - Fluid Pump OFF");
    Serial.println("PID 50  - PID Calculation Test");
    Serial.println("PIDOFF  - Stop PID");
    Serial.println("STOP    - Stop All Outputs");
    Serial.println("HELP    - Display Commands");

    Serial.println("==================================");
}

// ==========================================
// COMMAND PROCESSING
// ==========================================

void Process_Command(String command)
{
    command.trim();
    command.toUpperCase();

    if (command.length() == 0)
        return;

    if (command == "P")
    {
        Pressure_Test();
    }
    else if (command == "BON")
    {
        Buzzer_ON();
    }
    else if (command == "BOFF")
    {
        Buzzer_OFF();
    }
    else if (command == "M2ON")
    {
        Pump_ON();
    }
    else if (command == "M2OFF")
    {
        Pump_OFF();
    }
    else if (command.startsWith("PID "))
    {
        float target = command.substring(4).toFloat();
        PID_Start(target);
    }
    else if (command == "PIDOFF")
    {
        PID_Stop();
    }
    else if (command == "STOP")
    {
        Stop_All();
    }
    else if (command == "HELP")
    {
        Print_Help();
    }
    else
    {
        Serial.println("[ERROR] Invalid Command");
    }
}

// ==========================================
// SETUP
// ==========================================

void setup()
{
    // Set safe initial output states
    digitalWrite(MOTOR_PIN_1, HIGH);
    digitalWrite(MOTOR_PIN_2, LOW);
    digitalWrite(BUZZ_PIN, LOW);

    pinMode(MOTOR_PIN_1, OUTPUT);
    pinMode(MOTOR_PIN_2, OUTPUT);
    pinMode(BUZZ_PIN, OUTPUT);

    analogWrite(MOTOR_PIN_1, MOTOR_PWM_OFF);

    // ADC initialization
    pinMode(PD_PIN, INPUT);
    pinMode(OPPD_PIN, INPUT);

    analogReadResolution(12);

    analogSetPinAttenuation(PD_PIN, ADC_11db);
    analogSetPinAttenuation(OPPD_PIN, ADC_11db);

    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==================================");
    Serial.println("    LEOMED PCB TEST FIRMWARE");
    Serial.println("    ESP32-S3 WROOM");
    Serial.println("    BENCH DIAGNOSTIC MODE");
    Serial.println("==================================");

    Print_Help();
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop()
{
    static String command = "";

    // Non-blocking serial command reception
    while (Serial.available() > 0)
    {
        char c = Serial.read();

        if (c == '\n' || c == '\r')
        {
            Process_Command(command);
            command = "";
        }
        else if (command.length() < 64)
        {
            command += c;
        }
    }

    // Run PID calculations every 400 ms
    PID_Update();
}
