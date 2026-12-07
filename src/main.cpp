
#include <Arduino.h>
#include <DHTesp.h>
#include <math.h>
#include <stdint.h>

#include "ceiling_fan_model_float.h"
#include "lighting_model_float.h"
#include "plug_load_model_float.h"
#include "fcu_fan_model_float.h"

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

// Change this to 1, 2, 3, 4, or 5 in Wokwi.
#define ROOM_ID 1

enum RoomType {
    ADMIN_OFFICE,
    LECTURE_ROOM,
    RESEARCH_OFFICE,
    STUDENT_LIBRARY
};

RoomType roomType;

const char* getRoomTypeName(RoomType type) {
    switch (type) {
        case ADMIN_OFFICE:     return "Admin Office";
        case LECTURE_ROOM:     return "Lecture Room";
        case RESEARCH_OFFICE:  return "Research Office";
        case STUDENT_LIBRARY:  return "Student Library";
        default:               return "Unknown";
    }
}

void configureRoom() {
    switch (ROOM_ID) {
        case 1:
        case 2:
            roomType = LECTURE_ROOM;
            break;

        case 3:
            roomType = ADMIN_OFFICE;
            break;

        case 4:
            roomType = RESEARCH_OFFICE;
            break;

        case 5:
            roomType = STUDENT_LIBRARY;
            break;

        default:
            Serial.println("ERROR: Invalid ROOM_ID");
            while (true) {
                delay(1000);
            }
    }
}

// =====================================================
// 3. MODEL CONFIGURATION
// =====================================================

constexpr int GENERAL_FEATURE_COUNT = 17;
constexpr int FCU_FEATURE_COUNT = 15;

constexpr float OCCUPANT_COUNT = 2.0f;

// Controlled timestamp: Monday, 08:30
// Python dayofweek convention: Monday = 0

constexpr int SIM_HOUR = 8;
constexpr int SIM_MINUTE = 30;
constexpr int SIM_DAY_OF_WEEK = 0;

// =====================================================
// 4. GENERAL MODEL IMPUTATION MEDIANS
// =====================================================

// Shared by Ceiling Fan, Lighting, and Plug Load.
// Extracted from their fitted sklearn preprocessors.

constexpr float GENERAL_MEDIAN_VOC = 21.41176414f;
constexpr float GENERAL_MEDIAN_SOUND = 54.5892868f;
constexpr float GENERAL_MEDIAN_HUMIDITY = 65.70233154f;
constexpr float GENERAL_MEDIAN_TEMPERATURE = 27.3706665f;
constexpr float GENERAL_MEDIAN_ILLUMINANCE = 31.75f;
constexpr float GENERAL_MEDIAN_PM25 = 3.206896544f;
constexpr float GENERAL_MEDIAN_CO2 = 455.0666809f;
constexpr float GENERAL_MEDIAN_OCCUPANT_PRESENCE = 0.0f;
constexpr float GENERAL_MEDIAN_OCCUPANT_COUNT = 0.0f;

constexpr float GENERAL_MEDIAN_HOUR_SIN = 0.0218148850f;
constexpr float GENERAL_MEDIAN_HOUR_COS = 0.0f;
constexpr float GENERAL_MEDIAN_DAY_SIN = 0.4338837391f;
constexpr float GENERAL_MEDIAN_DAY_COS = -0.2225209340f;

// =====================================================
// 5. FCU MODEL IMPUTATION MEDIANS
// =====================================================

// Extracted from the FCU fitted preprocessor.
// These differ from the general model medians.

constexpr float FCU_MEDIAN_VOC = 20.0f;
constexpr float FCU_MEDIAN_SOUND = 51.95000076f;
constexpr float FCU_MEDIAN_HUMIDITY = 76.849666595f;
constexpr float FCU_MEDIAN_TEMPERATURE = 26.19566727f;
constexpr float FCU_MEDIAN_ILLUMINANCE = 0.0f;
constexpr float FCU_MEDIAN_PM25 = 4.0f;
constexpr float FCU_MEDIAN_CO2 = 436.2000122f;
constexpr float FCU_MEDIAN_OCCUPANT_PRESENCE = 0.0f;
constexpr float FCU_MEDIAN_OCCUPANT_COUNT = 0.0f;
constexpr float FCU_MEDIAN_FAN_SPEED = 0.0f;

// =====================================================
// 6. SIMULATION RANGES
// =====================================================

// Approximate P1-P99 training-data envelopes.
// These are synthetic ADC mappings, not sensor calibration.

constexpr float VOC_MIN = 20.0f;
constexpr float VOC_MAX = 287.158f;

constexpr float SOUND_MIN = 46.027f;
constexpr float SOUND_MAX = 63.717f;

constexpr float PM25_MIN = 0.690f;
constexpr float PM25_MAX = 22.105f;

constexpr float CO2_MIN = 402.233f;
constexpr float CO2_MAX = 710.510f;

constexpr float LUX_MIN = 0.0f;
constexpr float LUX_MAX = 1169.884f;

// =====================================================
// 7. SENSOR OBJECT AND STRUCTURE
// =====================================================

DHTesp dhtSensor;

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

// =====================================================
// 8. ADC CONVERSION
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

// FCU speed has a zero-inflated distribution.
//
// Potentiometer positions:
// 0-50%: 0 Hz
// 50-80%: approximately 27.18-30.31 Hz
// 80-100%: approximately 30.31-42.34 Hz

float mapFCUSpeed(int rawValue) {
    rawValue = constrain(rawValue, 0, 4095);

    float position = (float)rawValue / 4095.0f;

    if (position < 0.50f) {
        return 0.0f;
    }

    if (position < 0.80f) {
        float localPosition = (position - 0.50f) / 0.30f;

        return 27.179247f +
            localPosition * (30.312070f - 27.179247f);
    }

    float localPosition = (position - 0.80f) / 0.20f;

    return 30.312070f +
        localPosition * (42.338806f - 30.312070f);
}

// =====================================================
// 9. SENSOR READING
// =====================================================

SensorData readSensors() {
    SensorData data = {};

    // DHT22

    TempAndHumidity climate =
        dhtSensor.getTempAndHumidity();

    data.temperature = climate.temperature;
    data.humidity = climate.humidity;

    if (isnan(data.temperature)) {
        Serial.println("WARNING: Invalid temperature");
    }

    if (isnan(data.humidity)) {
        Serial.println("WARNING: Invalid humidity");
    }

    // PIR

    data.occupantPresence =
        digitalRead(PIR_PIN) == HIGH ? 1 : 0;

    // LDR

    data.illuminance = mapADCToRange(
        analogRead(LDR_PIN),
        LUX_MIN,
        LUX_MAX
    );

    // VOC

    data.voc = mapADCToRange(
        analogRead(VOC_PIN),
        VOC_MIN,
        VOC_MAX
    );

    // Sound

    data.sound = mapADCToRange(
        analogRead(SOUND_PIN),
        SOUND_MIN,
        SOUND_MAX
    );

    // PM2.5

    data.pm25 = mapADCToRange(
        analogRead(PM25_PIN),
        PM25_MIN,
        PM25_MAX
    );

    // CO2

    data.co2 = mapADCToRange(
        analogRead(CO2_PIN),
        CO2_MIN,
        CO2_MAX
    );

    // FCU fan speed

    data.fcuFanSpeed = mapFCUSpeed(
        analogRead(FCU_PIN)
    );

    return data;
}

// =====================================================
// 10. TIME FEATURE GENERATION
// =====================================================

void calculateTimeFeatures(
    float &hourSin,
    float &hourCos,
    float &daySin,
    float &dayCos
) {
    constexpr float pi_val = 3.14159265358979323846f;

    float decimalHour =
        SIM_HOUR + SIM_MINUTE / 60.0f;

    hourSin = sinf(
        2.0f * pi_val * decimalHour / 24.0f
    );

    hourCos = cosf(
        2.0f * pi_val * decimalHour / 24.0f
    );

    daySin = sinf(
        2.0f * pi_val * SIM_DAY_OF_WEEK / 7.0f
    );

    dayCos = cosf(
        2.0f * pi_val * SIM_DAY_OF_WEEK / 7.0f
    );
}

// =====================================================
// 11. GENERAL MODEL FEATURE CONSTRUCTION
// =====================================================

// Feature order must match the Python preprocessing:
//
// 0  VOC
// 1  Sound
// 2  Humidity
// 3  Temperature
// 4  Illuminance
// 5  PM2.5
// 6  CO2
// 7  Occupant presence
// 8  Occupant count
// 9  Hour sin
// 10 Hour cos
// 11 Day sin
// 12 Day cos
// 13 Admin office
// 14 Lecture room
// 15 Research office
// 16 Student library

void buildGeneralModelFeatures(
    const SensorData& data,
    float features[GENERAL_FEATURE_COUNT]
) {
    float hourSin;
    float hourCos;
    float daySin;
    float dayCos;

    calculateTimeFeatures(
        hourSin,
        hourCos,
        daySin,
        dayCos
    );

    // Numeric features

    features[0] = isfinite(data.voc)
        ? data.voc : GENERAL_MEDIAN_VOC;

    features[1] = isfinite(data.sound)
        ? data.sound : GENERAL_MEDIAN_SOUND;

    features[2] = isfinite(data.humidity)
        ? data.humidity : GENERAL_MEDIAN_HUMIDITY;

    features[3] = isfinite(data.temperature)
        ? data.temperature : GENERAL_MEDIAN_TEMPERATURE;

    features[4] = isfinite(data.illuminance)
        ? data.illuminance : GENERAL_MEDIAN_ILLUMINANCE;

    features[5] = isfinite(data.pm25)
        ? data.pm25 : GENERAL_MEDIAN_PM25;

    features[6] = isfinite(data.co2)
        ? data.co2 : GENERAL_MEDIAN_CO2;

    features[7] = (float)data.occupantPresence;
    features[8] = OCCUPANT_COUNT;

    // Time features

    features[9] = isfinite(hourSin)
        ? hourSin : GENERAL_MEDIAN_HOUR_SIN;

    features[10] = isfinite(hourCos)
        ? hourCos : GENERAL_MEDIAN_HOUR_COS;

    features[11] = isfinite(daySin)
        ? daySin : GENERAL_MEDIAN_DAY_SIN;

    features[12] = isfinite(dayCos)
        ? dayCos : GENERAL_MEDIAN_DAY_COS;

    // Room type one-hot encoding.
    // The order must match sklearn OneHotEncoder.categories_.

    features[13] = (roomType == ADMIN_OFFICE) ? 1.0f : 0.0f;
    features[14] = (roomType == LECTURE_ROOM) ? 1.0f : 0.0f;
    features[15] = (roomType == RESEARCH_OFFICE) ? 1.0f : 0.0f;
    features[16] = (roomType == STUDENT_LIBRARY) ? 1.0f : 0.0f;
}

// =====================================================
// 12. FCU MODEL FEATURE CONSTRUCTION
// =====================================================

// Feature order:
//
// 0  VOC
// 1  Sound
// 2  Humidity
// 3  Temperature
// 4  Illuminance
// 5  PM2.5
// 6  CO2
// 7  Occupant presence
// 8  Occupant count
// 9  Hour sin
// 10 Hour cos
// 11 Day sin
// 12 Day cos
// 13 FCU fan speed
// 14 Lecture room

void buildFCUModelFeatures(
    const SensorData& data,
    float features[FCU_FEATURE_COUNT]
) {
    float hourSin;
    float hourCos;
    float daySin;
    float dayCos;

    calculateTimeFeatures(
        hourSin,
        hourCos,
        daySin,
        dayCos
    );

    features[0] = isfinite(data.voc)
        ? data.voc : FCU_MEDIAN_VOC;

    features[1] = isfinite(data.sound)
        ? data.sound : FCU_MEDIAN_SOUND;

    features[2] = isfinite(data.humidity)
        ? data.humidity : FCU_MEDIAN_HUMIDITY;

    features[3] = isfinite(data.temperature)
        ? data.temperature : FCU_MEDIAN_TEMPERATURE;

    features[4] = isfinite(data.illuminance)
        ? data.illuminance : FCU_MEDIAN_ILLUMINANCE;

    features[5] = isfinite(data.pm25)
        ? data.pm25 : FCU_MEDIAN_PM25;

    features[6] = isfinite(data.co2)
        ? data.co2 : FCU_MEDIAN_CO2;

    features[7] = (float)data.occupantPresence;
    features[8] = OCCUPANT_COUNT;

    features[9] = hourSin;
    features[10] = hourCos;
    features[11] = daySin;
    features[12] = dayCos;

    features[13] = isfinite(data.fcuFanSpeed)
        ? data.fcuFanSpeed : FCU_MEDIAN_FAN_SPEED;

    // FCU model was trained only on Lecture Rooms.
    features[14] = 1.0f;
}

// =====================================================
// 13. MODEL INFERENCE
// =====================================================

float predictCeilingFanEnergy(
    const float features[GENERAL_FEATURE_COUNT]
) {
    return ceiling_fan_model_float_predict(
        features,
        GENERAL_FEATURE_COUNT
    );
}

float predictLightingEnergy(
    const float features[GENERAL_FEATURE_COUNT]
) {
    return lighting_model_float_predict(
        features,
        GENERAL_FEATURE_COUNT
    );
}

float predictPlugLoadEnergy(
    const float features[GENERAL_FEATURE_COUNT]
) {
    return plug_load_model_float_predict(
        features,
        GENERAL_FEATURE_COUNT
    );
}

float predictFCUEnergy(
    const float features[FCU_FEATURE_COUNT]
) {
    return fcu_fan_model_float_predict(
        features,
        FCU_FEATURE_COUNT
    );
}

// =====================================================
// 14. SERIAL MONITOR: SENSOR DATA
// =====================================================

void printSensorData(const SensorData& data) {
    Serial.println();
    Serial.println("========== SMART BRANCH MONITORING ==========");

    Serial.printf("Room ID           : %d\r\n", ROOM_ID);

    Serial.printf(
        "Room Type         : %s\r\n",
        getRoomTypeName(roomType)
    );

    Serial.println("---------------------------------------------");

    Serial.printf("Temperature       : %.2f C\r\n", data.temperature);
    Serial.printf("Humidity          : %.2f %%\r\n", data.humidity);

    Serial.printf("Occupant Presence : %d\r\n", data.occupantPresence);
    Serial.printf("Occupant Count    : %.0f\r\n", OCCUPANT_COUNT);

    Serial.println("---------------------------------------------");

    Serial.printf("Illuminance       : %.2f lux\r\n", data.illuminance);
    Serial.printf("VOC               : %.2f ppb\r\n", data.voc);
    Serial.printf("Sound             : %.2f dBA\r\n", data.sound);
    Serial.printf("PM2.5             : %.2f ug/m3\r\n", data.pm25);
    Serial.printf("CO2               : %.2f ppm\r\n", data.co2);
    Serial.printf("FCU Fan Speed     : %.2f Hz\r\n", data.fcuFanSpeed);

    Serial.println("---------------------------------------------");

    Serial.printf(
        "Simulation Time   : %02d:%02d\r\n",
        SIM_HOUR,
        SIM_MINUTE
    );

    Serial.println("Day               : Monday");
    Serial.println("=============================================");
}

// =====================================================
// 15. SERIAL MONITOR: GENERAL MODEL FEATURES
// =====================================================

void printGeneralModelFeatures(
    const float features[GENERAL_FEATURE_COUNT]
) {
    Serial.println();
    Serial.println("========== GENERAL MODEL INPUT ==========");

    for (int i = 0; i < GENERAL_FEATURE_COUNT; i++) {
        Serial.printf(
            "Feature [%02d] : %.8f\r\n",
            i,
            features[i]
        );
    }

    Serial.println("=========================================");
}

// =====================================================
// 16. SERIAL MONITOR: FCU MODEL FEATURES
// =====================================================

void printFCUModelFeatures(
    const float features[FCU_FEATURE_COUNT]
) {
    Serial.println();
    Serial.println("========== FCU MODEL INPUT ==========");

    for (int i = 0; i < FCU_FEATURE_COUNT; i++) {
        Serial.printf(
            "Feature [%02d] : %.8f\r\n",
            i,
            features[i]
        );
    }

    Serial.println("=====================================");
}

// =====================================================
// 17. SERIAL MONITOR: PREDICTIONS
// =====================================================

void printPredictions(
    float ceilingFanEnergy,
    float lightingEnergy,
    float plugLoadEnergy,
    bool fcuAvailable,
    float fcuEnergy
) {
    Serial.println();
    Serial.println("========== ENERGY PREDICTIONS ==========");

    Serial.printf(
        "Ceiling Fan Energy : %.8f kWh\r\n",
        ceilingFanEnergy
    );

    Serial.printf(
        "Lighting Energy   : %.8f kWh\r\n",
        lightingEnergy
    );

    Serial.printf(
        "Plug Load Energy  : %.8f kWh\r\n",
        plugLoadEnergy
    );

    if (fcuAvailable) {
        Serial.printf(
            "FCU Energy        : %.8f kWh\r\n",
            fcuEnergy
        );
    } else {
        Serial.println(
            "FCU Energy        : Not available for this room"
        );
    }

    Serial.println("----------------------------------------");
    Serial.println("Prediction Horizon: 5 minutes");
    Serial.println("========================================");
}

// =====================================================
// 18. SETUP
// =====================================================

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("Starting Smart Branch IoT...");

    configureRoom();

    dhtSensor.setup(DHT_PIN, DHTesp::DHT22);

    pinMode(PIR_PIN, INPUT);

    analogReadResolution(12);

    Serial.println("Room configuration completed.");

    Serial.printf(
        "Room: %d (%s)\r\n",
        ROOM_ID,
        getRoomTypeName(roomType)
    );

    Serial.println("Sensor initialization completed.");
    Serial.println("Ceiling Fan model loaded.");
    Serial.println("Lighting model loaded.");
    Serial.println("Plug Load model loaded.");

    if (roomType == LECTURE_ROOM) {
        Serial.println("FCU model available for this room.");
    } else {
        Serial.println(
            "FCU model skipped: this room is not supported by the FCU model."
        );
    }

    Serial.println("All applicable models initialized.");
}

// =====================================================
// 19. MAIN LOOP
// =====================================================

void loop() {
    // Step 1: Read sensors

    SensorData sensorData = readSensors();

    // Step 2: Display sensor readings

    printSensorData(sensorData);

    // Step 3: Construct the 17 general model features

    float generalFeatures[GENERAL_FEATURE_COUNT];

    buildGeneralModelFeatures(
        sensorData,
        generalFeatures
    );

    // Step 4: Display general model inputs

    printGeneralModelFeatures(generalFeatures);

    // Step 5: Run the three general models

    float ceilingFanEnergy =
        predictCeilingFanEnergy(generalFeatures);

    float lightingEnergy =
        predictLightingEnergy(generalFeatures);

    float plugLoadEnergy =
        predictPlugLoadEnergy(generalFeatures);

    // Step 6: Run FCU only for Lecture Rooms

    bool fcuAvailable = (roomType == LECTURE_ROOM);
    float fcuEnergy = 0.0f;

    if (fcuAvailable) {
        float fcuFeatures[FCU_FEATURE_COUNT];

        buildFCUModelFeatures(
            sensorData,
            fcuFeatures
        );

        printFCUModelFeatures(fcuFeatures);

        fcuEnergy = predictFCUEnergy(fcuFeatures);
    }

    // Step 7: Display all predictions

    printPredictions(
        ceilingFanEnergy,
        lightingEnergy,
        plugLoadEnergy,
        fcuAvailable,
        fcuEnergy
    );

    delay(2500);
}