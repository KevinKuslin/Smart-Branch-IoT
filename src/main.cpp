
#include <Arduino.h>
#include <DHTesp.h>
#include <math.h>

// =====================================================
// 1. SENSOR PIN CONFIGURATION
// =====================================================

#define DHT_PIN       15
#define PIR_PIN       27
#define LDR_PIN       32
#define VOC_PIN       33
#define SOUND_PIN     34
#define PM25_PIN      35
#define CO2_PIN       36
#define FCU_PIN       39

// =====================================================
// 2. ROOM CONFIGURATION
// =====================================================

// Change this value depending on the simulated room.
// Valid values: 1, 2, 3, 4, 5

#define ROOM_ID 1

enum RoomType {
    LECTURE_ROOM,
    OFFICE_ROOM,
    LIBRARY
};

RoomType roomType;

const char* getRoomTypeName(RoomType type) {
    switch (type) {
        case LECTURE_ROOM: return "Lecture Room";
        case OFFICE_ROOM:  return "Office Room";
        case LIBRARY:      return "Library";
        default:           return "Unknown";
    }
}

void configureRoom() {
    switch (ROOM_ID) {
        case 1:
        case 2:
            roomType = LECTURE_ROOM;
            break;

        case 3:
        case 4:
            roomType = OFFICE_ROOM;
            break;

        case 5:
            roomType = LIBRARY;
            break;

        default:
            Serial.println("ERROR: Invalid ROOM_ID");
            while (true) {
                delay(1000);
            }
    }
}

// =====================================================
// 3. SENSOR OBJECT
// =====================================================

DHTesp dhtSensor;

// =====================================================
// 4. SENSOR VALUE STRUCTURE
// =====================================================

struct SensorData {
    float temperature;
    float humidity;

    int occupantPresence;

    float illuminance;
    float voc;
    float sound;
    float pm25;
    float co2;

    float fcuFanSpeed;
};

// Occupant count is intentionally not measured here.
// It will come from the backend/dashboard.

// =====================================================
// 5. CONFIGURABLE SIMULATION RANGES
// =====================================================

// These are initial simulation ranges, NOT calibrated
// physical sensor measurements.
//
// Refine them using the actual training dataset ranges.

constexpr float VOC_MIN = 20.0f;
constexpr float VOC_MAX = 300.0f;

constexpr float SOUND_MIN = 44.7f;
constexpr float SOUND_MAX = 79.1f;

constexpr float PM25_MIN = 0.0f;
constexpr float PM25_MAX = 25.0f;

constexpr float CO2_MIN = 400.0f;
constexpr float CO2_MAX = 1000.0f;

// IMPORTANT:
// Replace these after inspecting the FCU training data.
constexpr float FCU_MIN_HZ = 0.0f;
constexpr float FCU_MAX_HZ = 50.0f;

// Initial synthetic illuminance range.
// This mapping is provisional and should be refined.
constexpr float LUX_MIN = 0.0f;
constexpr float LUX_MAX = 500.0f;

// =====================================================
// 6. ADC CONVERSION
// =====================================================

float mapADCToRange(
    int rawValue,
    float outputMin,
    float outputMax
) {
    rawValue = constrain(rawValue, 0, 4095);

    return outputMin +
        ((float)rawValue / 4095.0f) *
        (outputMax - outputMin);
}

// =====================================================
// 7. SENSOR READING
// =====================================================

SensorData readSensors() {

    SensorData data = {};

    // -------------------------------------------------
    // DHT22: Temperature and humidity
    // -------------------------------------------------

    TempAndHumidity climate =
        dhtSensor.getTempAndHumidity();

    if (!isnan(climate.temperature) &&
        !isnan(climate.humidity)) {

        data.temperature = climate.temperature;
        data.humidity = climate.humidity;

    } else {
        Serial.println("WARNING: DHT22 reading failed");

        data.temperature = NAN;
        data.humidity = NAN;
    }

    // -------------------------------------------------
    // PIR: Binary motion/presence indicator
    // -------------------------------------------------

    data.occupantPresence =
        digitalRead(PIR_PIN) == HIGH ? 1 : 0;

    // PIR detects motion, not guaranteed occupancy.
    // Occupant count remains independently controlled
    // by the backend/dashboard.

    // -------------------------------------------------
    // LDR: Illuminance
    // -------------------------------------------------

    int rawLDR = analogRead(LDR_PIN);

    // Verify the ADC direction in Wokwi before using
    // this mapping. The relationship may need reversing.
    data.illuminance = mapADCToRange(
        rawLDR,
        LUX_MIN,
        LUX_MAX
    );

    // -------------------------------------------------
    // VOC potentiometer
    // -------------------------------------------------

    int rawVOC = analogRead(VOC_PIN);

    data.voc = mapADCToRange(
        rawVOC,
        VOC_MIN,
        VOC_MAX
    );

    // -------------------------------------------------
    // Sound potentiometer
    // -------------------------------------------------

    int rawSound = analogRead(SOUND_PIN);

    data.sound = mapADCToRange(
        rawSound,
        SOUND_MIN,
        SOUND_MAX
    );

    // -------------------------------------------------
    // PM2.5 potentiometer
    // -------------------------------------------------

    int rawPM25 = analogRead(PM25_PIN);

    data.pm25 = mapADCToRange(
        rawPM25,
        PM25_MIN,
        PM25_MAX
    );

    // -------------------------------------------------
    // CO2 potentiometer
    // -------------------------------------------------

    int rawCO2 = analogRead(CO2_PIN);

    data.co2 = mapADCToRange(
        rawCO2,
        CO2_MIN,
        CO2_MAX
    );

    // -------------------------------------------------
    // FCU fan speed potentiometer
    // -------------------------------------------------

    int rawFCU = analogRead(FCU_PIN);

    data.fcuFanSpeed = mapADCToRange(
        rawFCU,
        FCU_MIN_HZ,
        FCU_MAX_HZ
    );

    return data;
}

// =====================================================
// 8. SERIAL MONITOR
// =====================================================



void printSensorData(const SensorData& data) {

    Serial.print("\r\n");
    Serial.println("========== SMART BRANCH MONITORING ==========");

    Serial.printf("Room ID           : %d\r\n", ROOM_ID);

    Serial.printf("Room Type         : %s\r\n",
                  getRoomTypeName(roomType));

    Serial.println("---------------------------------------------");

    if (!isnan(data.temperature)) {
        Serial.printf("Temperature       : %.2f C\r\n",
                      data.temperature);
    } else {
        Serial.println("Temperature       : ERROR");
    }

    if (!isnan(data.humidity)) {
        Serial.printf("Humidity          : %.2f %%\r\n",
                      data.humidity);
    } else {
        Serial.println("Humidity          : ERROR");
    }

    Serial.printf("Occupant Presence : %d\r\n",
                  data.occupantPresence);

    Serial.println("---------------------------------------------");

    Serial.printf("Illuminance       : %.2f lux\r\n",
                  data.illuminance);

    Serial.printf("VOC               : %.2f ppb\r\n",
                  data.voc);

    Serial.printf("Sound             : %.2f dBA\r\n",
                  data.sound);

    Serial.printf("PM2.5             : %.2f ug/m3\r\n",
                  data.pm25);

    Serial.printf("CO2               : %.2f ppm\r\n",
                  data.co2);

    if (roomType == LECTURE_ROOM) {
        Serial.printf("FCU Fan Speed     : %.2f Hz\r\n",
                      data.fcuFanSpeed);
    } else {
        Serial.println("FCU Fan Speed     : Not applicable");
    }

    Serial.println("=============================================");
}

// =====================================================
// 9. SETUP
// =====================================================

void setup() {

    Serial.begin(115200);
    delay(1000);

    Serial.println("\nStarting Smart Branch IoT...");

    configureRoom();

    dhtSensor.setup(DHT_PIN, DHTesp::DHT22);

    pinMode(PIR_PIN, INPUT);

    analogReadResolution(12);

    Serial.println("Room configuration completed.");
    Serial.printf("Room: %d (%s)\n",
                  ROOM_ID,
                  getRoomTypeName(roomType));

    Serial.println("Sensor initialization completed.");
}

// =====================================================
// 10. MAIN LOOP
// =====================================================

void loop() {

    SensorData sensorData = readSensors();

    printSensorData(sensorData);

    delay(2500);
}
