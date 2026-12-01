
#include <Arduino.h>

// Pin Configuration
#define PD_PIN    4
#define OPPD_PIN  5

// Sensor Configuration
const float SENSOR_SUPPLY = 3.3f;
const float KPA_TO_MMHG = 7.50062f;
const int SAMPLES = 50;

// Read average ADC voltage
float readVoltage(int pin)
{
    uint32_t total = 0;

    for (int i = 0; i < SAMPLES; i++)
    {
        total += analogReadMilliVolts(pin);
        delay(2);
    }

    return (total / (float)SAMPLES) / 1000.0f;
}

// Convert voltage to pressure in kPa
// MP3V5050V datasheet transfer function
float voltageToKPa(float voltage)
{
    return ((voltage / SENSOR_SUPPLY) - 0.94f)
           / 0.018f;
}

// Convert voltage to pressure in mmHg
float voltageToMMHg(float voltage)
{
    return voltageToKPa(voltage) * KPA_TO_MMHG;
}

void setup()
{
    Serial.begin(115200);
    delay(1500);

    // Configure ADC pins
    pinMode(PD_PIN, INPUT);
    pinMode(OPPD_PIN, INPUT);

    // 12-bit ADC resolution
    analogReadResolution(12);

    // Configure ADC attenuation
    analogSetPinAttenuation(PD_PIN, ADC_11db);
    analogSetPinAttenuation(OPPD_PIN, ADC_11db);

    Serial.println("==================================");
    Serial.println(" MP3V5050V PRESSURE SENSOR TEST");
    Serial.println(" ESP32-S3 WROOM");
    Serial.println("==================================");

    Serial.println("PD   : GPIO4");
    Serial.println("OPPD : GPIO5");
    Serial.println();
}

void loop()
{
    // Read sensor and buffered voltages
    float pdVoltage = readVoltage(PD_PIN);
    float oppdVoltage = readVoltage(OPPD_PIN);

    // Calculate signed gauge pressure
    float pdPressure = voltageToMMHg(pdVoltage);
    float oppdPressure = voltageToMMHg(oppdVoltage);

    // Calculate vacuum magnitude
    float pdVacuum = -pdPressure;
    float oppdVacuum = -oppdPressure;

    // Calculate differences
    float voltageDiff = fabsf(pdVoltage - oppdVoltage);
    float pressureDiff = fabsf(pdPressure - oppdPressure);

    // Display readings
    Serial.println("----------- PRESSURE TEST -----------");

    Serial.printf("PD Voltage       : %.3f V\n", pdVoltage);
    Serial.printf("OPPD Voltage     : %.3f V\n", oppdVoltage);

    Serial.println();

    Serial.printf("PD Pressure      : %.2f mmHg\n", pdPressure);
    Serial.printf("OPPD Pressure    : %.2f mmHg\n", oppdPressure);

    Serial.println();

    Serial.printf("PD Vacuum        : %.2f mmHg\n", pdVacuum);
    Serial.printf("OPPD Vacuum      : %.2f mmHg\n", oppdVacuum);

    Serial.println();

    Serial.printf("Voltage Error    : %.2f mV\n",
                  voltageDiff * 1000.0f);

    Serial.printf("Pressure Error   : %.2f mmHg\n",
                  pressureDiff);

    // Check op-amp input common-mode limitation
    if (pdVoltage > 2.5f)
    {
        Serial.println("WARNING: Possible op-amp input limitation");
    }

    // Check sensor operating range
    if (pdPressure < -375.03f || pdPressure > 0.0f)
    {
        Serial.println("WARNING: Outside nominal pressure range");
    }

    Serial.println("-------------------------------------");
    Serial.println();

    delay(500);
}
