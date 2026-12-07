#include <Arduino.h>
#include <DHTesp.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>
#include <stdint.h>
#include <new>
#include <esp_system.h>

#include "ceiling_fan_model_float.h"
#include "lighting_model_float.h"
#include "plug_load_model_float.h"
#include "fcu_fan_model_float.h"

/* ============================================================
   SMART BRANCH IOT - RESTRUCTURED FIRMWARE

   Main design differences:
   1. setup() initializes hardware and STARTS Wi-Fi; it does not
      wait in a connection loop.
   2. Sensor reading and ML inference run on a fixed interval.
   3. Wi-Fi and MQTT are maintained independently in loop().
   4. MQTT connection attempts are rate-limited and never use an
      endless while-loop.
   5. ML inference continues even when the network is unavailable.
   ============================================================ */

// ---------------------- 1. CONFIGURATION ----------------------

#define DHT_PIN       15
#define PIR_PIN       27
#define LDR_PIN       32
#define VOC_PIN       33
#define SOUND_PIN     34
#define PM25_PIN      35
#define CO2_PIN       36
#define FCU_PIN       39

#define ROOM_ID 1  // Valid values: 1, 2, 3, 4, 5

const char* const WIFI_SSID = "Wokwi-GUEST";
const char* const WIFI_PASSWORD = "";
const char* const MQTT_BROKER = "host.wokwi.internal";
constexpr uint16_t MQTT_PORT = 1883;
const char* const MQTT_CLIENT_ID = "smart-branch-room-1";

char TOPIC_SENSORS[64];
char TOPIC_PREDICTIONS[64];
char TOPIC_STATUS[64];

constexpr int GENERAL_FEATURE_COUNT = 17;
constexpr int FCU_FEATURE_COUNT = 15;
constexpr float OCCUPANT_COUNT = 2.0f;

constexpr int SIM_HOUR = 8;
constexpr int SIM_MINUTE = 30;
constexpr int SIM_DAY_OF_WEEK = 0;  // Monday = 0

constexpr unsigned long SENSOR_INTERVAL_MS = 2500UL;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 15000UL;
constexpr unsigned long MQTT_RETRY_INTERVAL_MS = 5000UL;

// ADC conversion envelopes (synthetic P1-P99 training-data ranges).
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

// General-model imputation medians.
constexpr float GENERAL_MEDIAN_VOC = 21.41176414f;
constexpr float GENERAL_MEDIAN_SOUND = 54.5892868f;
constexpr float GENERAL_MEDIAN_HUMIDITY = 65.70233154f;
constexpr float GENERAL_MEDIAN_TEMPERATURE = 27.3706665f;
constexpr float GENERAL_MEDIAN_ILLUMINANCE = 31.75f;
constexpr float GENERAL_MEDIAN_PM25 = 3.206896544f;
constexpr float GENERAL_MEDIAN_CO2 = 455.0666809f;
constexpr float GENERAL_MEDIAN_HOUR_SIN = 0.0218148850f;
constexpr float GENERAL_MEDIAN_HOUR_COS = 0.0f;
constexpr float GENERAL_MEDIAN_DAY_SIN = 0.4338837391f;
constexpr float GENERAL_MEDIAN_DAY_COS = -0.2225209340f;

// FCU-model imputation medians.
constexpr float FCU_MEDIAN_VOC = 20.0f;
constexpr float FCU_MEDIAN_SOUND = 51.95000076f;
constexpr float FCU_MEDIAN_HUMIDITY = 76.849666595f;
constexpr float FCU_MEDIAN_TEMPERATURE = 26.19566727f;
constexpr float FCU_MEDIAN_ILLUMINANCE = 0.0f;
constexpr float FCU_MEDIAN_PM25 = 4.0f;
constexpr float FCU_MEDIAN_CO2 = 436.2000122f;
constexpr float FCU_MEDIAN_FAN_SPEED = 0.0f;

// ---------------------- 2. TYPES AND GLOBAL OBJECTS ----------------------

enum RoomType {
    ADMIN_OFFICE,
    LECTURE_ROOM,
    RESEARCH_OFFICE,
    STUDENT_LIBRARY
};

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

struct Predictions {
    float ceilingFanKwh;
    float lightingKwh;
    float plugLoadKwh;
    float fcuKwh;
    bool fcuAvailable;
};

// These are the only non-constant global objects used by the application.
DHTesp* dhtSensor = nullptr;
WiFiClient* networkClient = nullptr;
PubSubClient* mqttClient = nullptr;

RoomType roomType = LECTURE_ROOM;
bool roomConfigurationValid = false;
bool applicationReady = false;
bool wifiWasConnected = false;

unsigned long nextWifiRetryAt = 0;
unsigned long nextMqttAttemptAt = 0;
unsigned long lastSensorCycleAt = 0;

// ---------------------- 3. SMALL UTILITIES ----------------------

bool timeReached(unsigned long now, unsigned long target) {
    return static_cast<int32_t>(now - target) >= 0;
}

float finiteOr(float value, float fallback) {
    return isfinite(value) ? value : fallback;
}

const char* getRoomTypeName(RoomType type) {
    switch (type) {
        case ADMIN_OFFICE: return "Admin Office";
        case LECTURE_ROOM: return "Lecture Room";
        case RESEARCH_OFFICE: return "Research Office";
        case STUDENT_LIBRARY: return "Student Library";
        default: return "Unknown";
    }
}

bool configureRoom() {
    switch (ROOM_ID) {
        case 1:
        case 2:
            roomType = LECTURE_ROOM;
            return true;
        case 3:
            roomType = ADMIN_OFFICE;
            return true;
        case 4:
            roomType = RESEARCH_OFFICE;
            return true;
        case 5:
            roomType = STUDENT_LIBRARY;
            return true;
        default:
            return false;
    }
}

float mapADCToRange(int rawValue, float outputMin, float outputMax) {
    const int boundedValue = constrain(rawValue, 0, 4095);
    const float fraction = static_cast<float>(boundedValue) / 4095.0f;
    return outputMin + fraction * (outputMax - outputMin);
}

float mapFCUSpeed(int rawValue) {
    const int boundedValue = constrain(rawValue, 0, 4095);
    const float position = static_cast<float>(boundedValue) / 4095.0f;

    if (position < 0.50f) {
        return 0.0f;
    }

    if (position < 0.80f) {
        const float localPosition = (position - 0.50f) / 0.30f;
        return 27.179247f +
               localPosition * (30.312070f - 27.179247f);
    }

    const float localPosition = (position - 0.80f) / 0.20f;
    return 30.312070f +
           localPosition * (42.338806f - 30.312070f);
}

// ---------------------- 4. SENSOR ACQUISITION ----------------------

bool allocateRuntimeObjects() {
    // Construct library objects only after Serial has started. This avoids
    // running their constructors during global startup.
    dhtSensor = new (std::nothrow) DHTesp();
    networkClient = new (std::nothrow) WiFiClient();

    if (dhtSensor == nullptr || networkClient == nullptr) {
        Serial.println(F("ERROR: Could not allocate sensor/network objects."));
        return false;
    }

    mqttClient = new (std::nothrow) PubSubClient(*networkClient);
    if (mqttClient == nullptr) {
        Serial.println(F("ERROR: Could not allocate MQTT client."));
        return false;
    }

    return true;
}

void initializeSensors() {
    dhtSensor->setup(DHT_PIN, DHTesp::DHT22);
    pinMode(PIR_PIN, INPUT);
    analogReadResolution(12);

    Serial.println(F("Sensors initialized."));
}

SensorData readSensors() {
    SensorData data = {};

    const TempAndHumidity climate = dhtSensor->getTempAndHumidity();
    data.temperature = climate.temperature;
    data.humidity = climate.humidity;

    data.occupantPresence = (digitalRead(PIR_PIN) == HIGH) ? 1 : 0;
    data.illuminance = mapADCToRange(analogRead(LDR_PIN), LUX_MIN, LUX_MAX);
    data.voc = mapADCToRange(analogRead(VOC_PIN), VOC_MIN, VOC_MAX);
    data.sound = mapADCToRange(analogRead(SOUND_PIN), SOUND_MIN, SOUND_MAX);
    data.pm25 = mapADCToRange(analogRead(PM25_PIN), PM25_MIN, PM25_MAX);
    data.co2 = mapADCToRange(analogRead(CO2_PIN), CO2_MIN, CO2_MAX);
    data.fcuFanSpeed = mapFCUSpeed(analogRead(FCU_PIN));

    return data;
}

void printSensorData(const SensorData& data) {
    Serial.println();
    Serial.println(F("========== SMART BRANCH MONITORING =========="));
    Serial.printf("Room ID           : %d\r\n", ROOM_ID);
    Serial.printf("Room Type         : %s\r\n", getRoomTypeName(roomType));
    Serial.println(F("----------------------------------------------"));
    Serial.printf("Temperature       : %.2f C\r\n", data.temperature);
    Serial.printf("Humidity          : %.2f %%\r\n", data.humidity);
    Serial.printf("Occupant Presence : %d\r\n", data.occupantPresence);
    Serial.printf("Occupant Count    : %.0f\r\n", OCCUPANT_COUNT);
    Serial.println(F("----------------------------------------------"));
    Serial.printf("Illuminance       : %.2f lux\r\n", data.illuminance);
    Serial.printf("VOC               : %.2f ppb\r\n", data.voc);
    Serial.printf("Sound             : %.2f dBA\r\n", data.sound);
    Serial.printf("PM2.5             : %.2f ug/m3\r\n", data.pm25);
    Serial.printf("CO2               : %.2f ppm\r\n", data.co2);
    Serial.printf("FCU Fan Speed     : %.2f Hz\r\n", data.fcuFanSpeed);
    Serial.printf("Simulation Time   : %02d:%02d Monday\r\n", SIM_HOUR, SIM_MINUTE);
    Serial.println(F("=============================================="));
}

// ---------------------- 5. FEATURE ENGINEERING ----------------------

void calculateTimeFeatures(float& hourSin, float& hourCos,
                           float& daySin, float& dayCos) {
    constexpr float PI_VALUE = 3.14159265358979323846f;
    const float decimalHour = static_cast<float>(SIM_HOUR) +
                              static_cast<float>(SIM_MINUTE) / 60.0f;
    const float hourAngle = 2.0f * PI_VALUE * decimalHour / 24.0f;
    const float dayAngle = 2.0f * PI_VALUE * SIM_DAY_OF_WEEK / 7.0f;

    hourSin = sinf(hourAngle);
    hourCos = cosf(hourAngle);
    daySin = sinf(dayAngle);
    dayCos = cosf(dayAngle);
}

// General feature order must remain identical to the Python pipeline:
// VOC, sound, humidity, temperature, illuminance, PM2.5, CO2,
// occupant presence, occupant count, hour sin, hour cos, day sin,
// day cos, Admin Office, Lecture Room, Research Office, Student Library.
void buildGeneralFeatures(const SensorData& data,
                          float features[GENERAL_FEATURE_COUNT]) {
    float hourSin, hourCos, daySin, dayCos;
    calculateTimeFeatures(hourSin, hourCos, daySin, dayCos);

    features[0] = finiteOr(data.voc, GENERAL_MEDIAN_VOC);
    features[1] = finiteOr(data.sound, GENERAL_MEDIAN_SOUND);
    features[2] = finiteOr(data.humidity, GENERAL_MEDIAN_HUMIDITY);
    features[3] = finiteOr(data.temperature, GENERAL_MEDIAN_TEMPERATURE);
    features[4] = finiteOr(data.illuminance, GENERAL_MEDIAN_ILLUMINANCE);
    features[5] = finiteOr(data.pm25, GENERAL_MEDIAN_PM25);
    features[6] = finiteOr(data.co2, GENERAL_MEDIAN_CO2);
    features[7] = static_cast<float>(data.occupantPresence);
    features[8] = OCCUPANT_COUNT;
    features[9] = finiteOr(hourSin, GENERAL_MEDIAN_HOUR_SIN);
    features[10] = finiteOr(hourCos, GENERAL_MEDIAN_HOUR_COS);
    features[11] = finiteOr(daySin, GENERAL_MEDIAN_DAY_SIN);
    features[12] = finiteOr(dayCos, GENERAL_MEDIAN_DAY_COS);
    features[13] = (roomType == ADMIN_OFFICE) ? 1.0f : 0.0f;
    features[14] = (roomType == LECTURE_ROOM) ? 1.0f : 0.0f;
    features[15] = (roomType == RESEARCH_OFFICE) ? 1.0f : 0.0f;
    features[16] = (roomType == STUDENT_LIBRARY) ? 1.0f : 0.0f;
}

// FCU feature order:
// VOC, sound, humidity, temperature, illuminance, PM2.5, CO2,
// occupant presence, occupant count, hour sin, hour cos, day sin,
// day cos, FCU fan speed, Lecture Room.
void buildFCUFeatures(const SensorData& data,
                      float features[FCU_FEATURE_COUNT]) {
    float hourSin, hourCos, daySin, dayCos;
    calculateTimeFeatures(hourSin, hourCos, daySin, dayCos);

    features[0] = finiteOr(data.voc, FCU_MEDIAN_VOC);
    features[1] = finiteOr(data.sound, FCU_MEDIAN_SOUND);
    features[2] = finiteOr(data.humidity, FCU_MEDIAN_HUMIDITY);
    features[3] = finiteOr(data.temperature, FCU_MEDIAN_TEMPERATURE);
    features[4] = finiteOr(data.illuminance, FCU_MEDIAN_ILLUMINANCE);
    features[5] = finiteOr(data.pm25, FCU_MEDIAN_PM25);
    features[6] = finiteOr(data.co2, FCU_MEDIAN_CO2);
    features[7] = static_cast<float>(data.occupantPresence);
    features[8] = OCCUPANT_COUNT;
    features[9] = hourSin;
    features[10] = hourCos;
    features[11] = daySin;
    features[12] = dayCos;
    features[13] = finiteOr(data.fcuFanSpeed, FCU_MEDIAN_FAN_SPEED);
    features[14] = 1.0f;  // FCU model is trained for Lecture Rooms only.
}

// ---------------------- 6. MACHINE-LEARNING INFERENCE ----------------------

Predictions runInference(const SensorData& data) {
    float generalFeatures[GENERAL_FEATURE_COUNT];
    buildGeneralFeatures(data, generalFeatures);

    Predictions result = {};
    result.ceilingFanKwh = ceiling_fan_model_float_predict(
        generalFeatures, static_cast<int32_t>(GENERAL_FEATURE_COUNT));
    result.lightingKwh = lighting_model_float_predict(
        generalFeatures, static_cast<int32_t>(GENERAL_FEATURE_COUNT));
    result.plugLoadKwh = plug_load_model_float_predict(
        generalFeatures, static_cast<int32_t>(GENERAL_FEATURE_COUNT));

    result.fcuAvailable = (roomType == LECTURE_ROOM);
    result.fcuKwh = 0.0f;

    if (result.fcuAvailable) {
        float fcuFeatures[FCU_FEATURE_COUNT];
        buildFCUFeatures(data, fcuFeatures);
        result.fcuKwh = fcu_fan_model_float_predict(
            fcuFeatures, static_cast<int32_t>(FCU_FEATURE_COUNT));
    }

    return result;
}

void printPredictions(const Predictions& result) {
    Serial.println();
    Serial.println(F("========== ENERGY PREDICTIONS =========="));
    Serial.printf("Ceiling Fan Energy : %.8f kWh\r\n", result.ceilingFanKwh);
    Serial.printf("Lighting Energy    : %.8f kWh\r\n", result.lightingKwh);
    Serial.printf("Plug Load Energy   : %.8f kWh\r\n", result.plugLoadKwh);

    if (result.fcuAvailable) {
        Serial.printf("FCU Energy         : %.8f kWh\r\n", result.fcuKwh);
    } else {
        Serial.println(F("FCU Energy         : Not available for this room"));
    }

    Serial.println(F("Prediction Horizon : 5 minutes"));
    Serial.println(F("========================================="));
}

// ---------------------- 7. WI-FI AND MQTT SERVICE ----------------------

void startWiFi() {
    Serial.println();
    Serial.println(F("Starting Wi-Fi connection (non-blocking)..."));

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    nextWifiRetryAt = millis() + WIFI_RETRY_INTERVAL_MS;
}

void serviceWiFi(unsigned long now) {
    if (WiFi.status() == WL_CONNECTED) {
        if (!wifiWasConnected) {
            wifiWasConnected = true;
            nextMqttAttemptAt = 0;
            Serial.println(F("Wi-Fi connected."));
            Serial.print(F("IP address: "));
            Serial.println(WiFi.localIP());
        }
        return;
    }

    if (wifiWasConnected) {
        wifiWasConnected = false;
        Serial.println(F("Wi-Fi connection lost."));
        if (mqttClient->connected()) {
            mqttClient->disconnect();
        }
    }

    if (timeReached(now, nextWifiRetryAt)) {
        Serial.println(F("Retrying Wi-Fi connection..."));
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        nextWifiRetryAt = now + WIFI_RETRY_INTERVAL_MS;
    }
}

void serviceMQTT(unsigned long now) {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    if (mqttClient->connected()) {
        mqttClient->loop();
        return;
    }

    if (!timeReached(now, nextMqttAttemptAt)) {
        return;
    }

    // Schedule the next attempt before connecting, so a failed attempt
    // cannot create a rapid retry loop.
    nextMqttAttemptAt = now + MQTT_RETRY_INTERVAL_MS;
    Serial.println(F("Attempting MQTT connection..."));

    if (mqttClient->connect(MQTT_CLIENT_ID)) {
        Serial.println(F("MQTT connected."));
        mqttClient->publish(TOPIC_STATUS, "ESP32 connected", true);
    } else {
        Serial.print(F("MQTT connection failed. State: "));
        Serial.println(mqttClient->state());
    }
}

// ---------------------- 8. MQTT PUBLISHING ----------------------

void publishSensorData(const SensorData& data) {
    if (!mqttClient->connected()) {
        return;
    }

    // Use finite fallback values so the payload always remains valid JSON
    // even when the DHT22 returns NaN during its first reading.
    char payload[384];
    const int written = snprintf(
        payload, sizeof(payload),
        "{\"room_id\":%d,\"room_type\":\"%s\","
        "\"temperature\":%.2f,\"humidity\":%.2f,"
        "\"occupant_presence\":%d,\"occupant_count\":%.0f,"
        "\"illuminance\":%.2f,\"voc\":%.2f,\"sound\":%.2f,"
        "\"pm25\":%.2f,\"co2\":%.2f,\"fcu_fan_speed\":%.2f}",
        ROOM_ID,
        getRoomTypeName(roomType),
        finiteOr(data.temperature, GENERAL_MEDIAN_TEMPERATURE),
        finiteOr(data.humidity, GENERAL_MEDIAN_HUMIDITY),
        data.occupantPresence,
        OCCUPANT_COUNT,
        finiteOr(data.illuminance, GENERAL_MEDIAN_ILLUMINANCE),
        finiteOr(data.voc, GENERAL_MEDIAN_VOC),
        finiteOr(data.sound, GENERAL_MEDIAN_SOUND),
        finiteOr(data.pm25, GENERAL_MEDIAN_PM25),
        finiteOr(data.co2, GENERAL_MEDIAN_CO2),
        finiteOr(data.fcuFanSpeed, FCU_MEDIAN_FAN_SPEED));

    if (written < 0 || static_cast<size_t>(written) >= sizeof(payload)) {
        Serial.println(F("Sensor MQTT payload formatting failed."));
        return;
    }

    const bool published = mqttClient->publish(TOPIC_SENSORS, payload);
    Serial.println(published ? F("Sensor data published to MQTT.")
                             : F("Sensor MQTT publish failed."));
}

void publishPredictions(const Predictions& result) {
    if (!mqttClient->connected()) {
        return;
    }

    char payload[320];
    int written;

    if (result.fcuAvailable) {
        written = snprintf(
            payload, sizeof(payload),
            "{\"room_id\":%d,\"room_type\":\"%s\","
            "\"prediction_horizon_minutes\":5,"
            "\"ceiling_fan_kwh\":%.8f,\"lighting_kwh\":%.8f,"
            "\"plug_load_kwh\":%.8f,\"fcu_kwh\":%.8f}",
            ROOM_ID, getRoomTypeName(roomType),
            result.ceilingFanKwh, result.lightingKwh,
            result.plugLoadKwh, result.fcuKwh);
    } else {
        written = snprintf(
            payload, sizeof(payload),
            "{\"room_id\":%d,\"room_type\":\"%s\","
            "\"prediction_horizon_minutes\":5,"
            "\"ceiling_fan_kwh\":%.8f,\"lighting_kwh\":%.8f,"
            "\"plug_load_kwh\":%.8f,\"fcu_kwh\":null}",
            ROOM_ID, getRoomTypeName(roomType),
            result.ceilingFanKwh, result.lightingKwh,
            result.plugLoadKwh);
    }

    if (written < 0 || static_cast<size_t>(written) >= sizeof(payload)) {
        Serial.println(F("Prediction MQTT payload formatting failed."));
        return;
    }

    const bool published = mqttClient->publish(TOPIC_PREDICTIONS, payload);
    Serial.println(published ? F("Predictions published to MQTT.")
                             : F("Prediction MQTT publish failed."));
}

// ---------------------- 9. MAIN APPLICATION ----------------------

void runMonitoringCycle() {
    Serial.println();
    Serial.println(F("--- New monitoring cycle ---"));

    const SensorData sensorData = readSensors();
    printSensorData(sensorData);

    Serial.println(F("Running local ML inference..."));
    const Predictions predictions = runInference(sensorData);
    printPredictions(predictions);
    Serial.println(F("ML inference completed."));

    // Publishing is conditional. A network outage must not stop inference.
    publishSensorData(sensorData);
    publishPredictions(predictions);
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F(" SMART BRANCH IOT - STARTUP"));
    Serial.println(F("========================================"));
    Serial.print(F("Reset reason: "));
    Serial.println(static_cast<int>(esp_reset_reason()));
    Serial.print(F("Free heap: "));
    Serial.println(ESP.getFreeHeap());

    roomConfigurationValid = configureRoom();
    if (!roomConfigurationValid) {
        Serial.println(F("ERROR: ROOM_ID must be between 1 and 5."));
        return;
    }

    Serial.print(F("Room: "));
    Serial.println(getRoomTypeName(roomType));

    if (!allocateRuntimeObjects()) {
        Serial.println(F("Startup aborted: runtime object allocation failed."));
        return;
    }

    initializeSensors();

    // Build room-specific topic names and configure MQTT. No connection
    // attempt is made inside setup().
    snprintf(TOPIC_SENSORS, sizeof(TOPIC_SENSORS),
             "smartbranch/room/%d/sensors", ROOM_ID);
    snprintf(TOPIC_PREDICTIONS, sizeof(TOPIC_PREDICTIONS),
             "smartbranch/room/%d/predictions", ROOM_ID);
    snprintf(TOPIC_STATUS, sizeof(TOPIC_STATUS),
             "smartbranch/room/%d/status", ROOM_ID);

    mqttClient->setServer(MQTT_BROKER, MQTT_PORT);
    mqttClient->setKeepAlive(30);
    mqttClient->setSocketTimeout(3);
    if (!mqttClient->setBufferSize(512)) {
        Serial.println(F("WARNING: MQTT buffer allocation failed."));
    }

    Serial.println(F("Starting network services..."));
    startWiFi();

    lastSensorCycleAt = millis() - SENSOR_INTERVAL_MS;
    applicationReady = true;
    Serial.println(F("Startup complete. Monitoring will continue offline if needed."));
}

void loop() {
    if (!applicationReady) {
        delay(1000);
        return;
    }

    const unsigned long now = millis();

    // Network maintenance is independent from sensor sampling and ML.
    serviceWiFi(now);
    serviceMQTT(now);

    if (now - lastSensorCycleAt >= SENSOR_INTERVAL_MS) {
        lastSensorCycleAt = now;
        runMonitoringCycle();
    }

    // Allow the ESP32 networking/Wi-Fi tasks to run.
    delay(10);
}