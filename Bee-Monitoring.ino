// Nyuki - Tech Enhanced Version with AM2305 and Last Payload Network Updates

// Select the Corresponding Model
#define SIM800L_IP5306_VERSION_20200811

#include "utilities.h"

// Select your modem
#define TINY_GSM_MODEM_SIM800

// Libraries
#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <time.h>
#include "esp_sleep.h"
#include "esp_adc_cal.h"
#include "esp_task_wdt.h"

#define WDT_TIMEOUT 30
#define WDT_RESET_INTERVAL 5000

unsigned long lastWdtReset = 0;
bool watchdogInitialized = false;

// Serial Setup
#define SerialMonitor Serial
#define SerialAT Serial1

// Debug options
// #define DUMP_AT_COMMANDS
#define TINY_GSM_DEBUG SerialMonitor

// Network configuration
#define TINY_GSM_USE_GPRS true
#define TINY_GSM_USE_WIFI false

// GSM/GPRS and MQTT Configuration
#define GSM_PIN ""
const char apn[] = "safaricom";
const char gprsUser[] = "saf";
const char gprsPass[] = "data";

const char* broker = "mqtt.wirelessplanet.co.ke";
const char* mqtt_user = "admin";
const char* mqtt_pass = "root";

const char* json_topic = "BeeHive Monitoring";
const char* bcd_topic_base = "beehive/frame";
const char* deviceName = "Bee-01";

TinyGsm modem(SerialAT);
TinyGsmClient client(modem);
PubSubClient mqtt(client);

// BCD DateTime Structure - MUST be declared before use
struct BCDDateTime {
  uint8_t second;
  uint8_t minute;
  uint8_t hour;
  uint8_t day;
  uint8_t month;
  uint8_t year;
};

// Network Signal Structure
struct NetworkSignal {
  int rssi;      // Signal strength (dBm)
  int ber;       // Bit Error Rate
  int csq_rssi;  // CSQ RSSI value (0-31)
  int csq_qual;  // CSQ quality (0-7)
  String operator_name;
  String network_mode;
  bool valid;
};

// Enhanced Payload Structure
struct SensorPayload {
  uint32_t timestamp;
  uint32_t measured_time;
  uint32_t transmitted_time;
  uint16_t payload_id;
  float temperature;
  float humidity;
  float battery_voltage;
  int battery_percentage;
  NetworkSignal signal_info;  // Added network signal info
  bool valid;
  bool transmitted;
};

// RTC MEMORY VARIABLES
RTC_DATA_ATTR int rtc_buffer_index = 0;
RTC_DATA_ATTR int bootCount = 0;
RTC_DATA_ATTR uint16_t rtc_payload_id = 0;
RTC_DATA_ATTR bool rtc_first_boot = true;
RTC_DATA_ATTR SensorPayload rtc_payload_buffer[8];

int& bufferIndex = rtc_buffer_index;
uint16_t& current_payload_id = rtc_payload_id;
SensorPayload* payloadBuffer = rtc_payload_buffer;

// BCD Protocol Configuration
#define FRAME_START 0x68
#define FRAME_END 0x16
#define DEVICE_TYPE 0x10
#define CONTROL_CODE_NORMAL 0x84

const uint32_t DEVICE_BASE_ID = 2300800;
const uint8_t DEVICE_NUMBER = 1;
const uint32_t ENCODED_DEVICE_ID = DEVICE_BASE_ID + DEVICE_NUMBER;

#define PAYLOAD_BUFFER_SIZE 8

// Timing Configuration
#define DEVELOPMENT_MODE true

#ifdef DEVELOPMENT_MODE
//   const int MEASUREMENT_INTERVAL = 120; //10
//   const int TRANSMISSION_INTERVAL = 600; // 80
const int MEASUREMENT_INTERVAL = 10;   //10
const int TRANSMISSION_INTERVAL = 80;  // 80
const char* mode_name = "DEVELOPMENT";
#else
const int MEASUREMENT_INTERVAL = 900;
const int TRANSMISSION_INTERVAL = 7200;
const char* mode_name = "PRODUCTION";
#endif

// AM2305 Setup (3-wire: VCC, GND, Signal)
#define DHTPIN 15
#define DHTTYPE DHT22  // AM2305 is compatible with DHT22 protocol
DHT dht(DHTPIN, DHTTYPE);

// State Variables
enum SystemState {
  STATE_MEASUREMENT_ONLY,
  STATE_NETWORK_ACTIVE,
  STATE_MQTT_CONNECTED
};

SystemState currentState = STATE_MEASUREMENT_ONLY;
bool networkConnected = false;
bool timeIsSynced = false;
unsigned long timeOffset = 0;
unsigned long lastTimeSync = 0;
unsigned long lastMeasurement = 0;
unsigned long lastTransmission = 0;
const unsigned long TIME_SYNC_INTERVAL = 3600000;

// Battery Configuration
#define BATTERY_ADC_PIN 35
const float ADC_VREF = 3.3;
const int ADC_RESOLUTION = 4096;
const float R1 = 10000;
const float R2 = 10000;
const float VOLTAGE_DIVIDER_RATIO = (R1 + R2) / R2;

// MQTT Connection Management
int mqttReconnectAttempts = 0;
const int MAX_MQTT_RECONNECT_ATTEMPTS = 5;
unsigned long lastMqttConnectAttempt = 0;
const unsigned long MQTT_RECONNECT_DELAY = 30000;  // 30 seconds

// Function Declarations
uint8_t decimalToBCD(uint8_t decimal);
BCDDateTime getCurrentBCDTime();
uint8_t calculateChecksum(uint8_t* data, int length);
bool syncPreciseNetworkTime();
NetworkSignal readNetworkSignal();
bool activateNetworkForTransmission();
void deactivateNetwork();
bool shouldKeepNetworkActive();
bool attemptMqttReconnection(unsigned long currentTime);
void takeMeasurement();
void updateLastPayloadNetworkInfo();
void createEnhancedBCDFrame(SensorPayload& payload, uint8_t* frame, int& frameLength);
void transmitPayloads();
bool transmitEnhancedBCDFrame(SensorPayload& payload);
void handleSerialCommands();
const char* getStateString(SystemState state);
void displayEnhancedPayload(SensorPayload& payload);
void displaySystemStatus();
void initializeBasicTime();
void setupModemAndNetwork();
void initializeBatteryADC();
float readBatteryVoltage();
int getBatteryPercentage(float voltage);
void calibrateBatteryVoltage();
void initializeWatchdog();
void feedWatchdog();
void handleWakeUp();
bool shouldEnterDeepSleep();
void enterDeepSleep();

void setup() {
  SerialMonitor.begin(115200);
  delay(100);

  handleWakeUp();

  SerialMonitor.println("=== BEEHIVE MONITORING SYSTEM ENHANCED ===");
  SerialMonitor.printf("Mode: %s\n", mode_name);
  SerialMonitor.printf("Sensor: AM2305 (3-wire temperature & humidity)\n");
  SerialMonitor.printf("Encoded Device ID: %lu\n", ENCODED_DEVICE_ID);
  SerialMonitor.printf("Using RTC memory buffer (survives deep sleep)\n");

  dht.begin();
  SerialMonitor.println("AM2305 sensor initialized");

  initializeBatteryADC();
  initializeWatchdog();
  feedWatchdog();

  // Initialize basic time
  initializeBasicTime();

  // Start in measurement-only mode
  currentState = STATE_MEASUREMENT_ONLY;
  SerialMonitor.println("Starting in MEASUREMENT_ONLY mode - network activation deferred");

  unsigned long currentTime = millis();
  lastMeasurement = currentTime - (MEASUREMENT_INTERVAL * 1000UL) - 1000;
  lastTransmission = currentTime;
  lastWdtReset = currentTime;

  SerialMonitor.println("=== SYSTEM READY ===");
  SerialMonitor.printf("Device: %s (ID: %lu)\n", deviceName, ENCODED_DEVICE_ID);
  SerialMonitor.printf("RTC Buffer: %d/%d payloads\n", bufferIndex, PAYLOAD_BUFFER_SIZE);
  SerialMonitor.println("Ready for offline measurements with network activation on demand");
  SerialMonitor.println("Last payload will be updated with network parameters during transmission");
  SerialMonitor.println("================================");

  feedWatchdog();
}

void loop() {
  unsigned long currentTime = millis();

  // Feed watchdog
  if (currentTime - lastWdtReset >= WDT_RESET_INTERVAL) {
    feedWatchdog();
    lastWdtReset = currentTime;
  }

  handleSerialCommands();
  feedWatchdog();

  // Debug output
  static unsigned long lastDebug = 0;
#ifdef DEVELOPMENT_MODE
  unsigned long debugInterval = 5000;
#else
  unsigned long debugInterval = 10000;
#endif

  if (currentTime - lastDebug >= debugInterval) {
    SerialMonitor.printf("State: %s, Buffer: %d/%d, Next measurement: %lus\n",
                         getStateString(currentState), bufferIndex, PAYLOAD_BUFFER_SIZE,
                         ((MEASUREMENT_INTERVAL * 1000UL) - (currentTime - lastMeasurement)) / 1000);
    lastDebug = currentTime;
  }

  // Measurement check - always active regardless of network state
  if (currentTime - lastMeasurement >= (MEASUREMENT_INTERVAL * 1000UL)) {
    SerialMonitor.println("=== MEASUREMENT TIME ===");
    takeMeasurement();
    feedWatchdog();
    lastMeasurement = currentTime;
  }

  // Enhanced transmission logic with last payload network update
  bool timeForTransmission = (currentTime - lastTransmission >= (TRANSMISSION_INTERVAL * 1000UL));
  bool bufferNeedsTransmission = (bufferIndex >= PAYLOAD_BUFFER_SIZE);

  static unsigned long lastTransmissionAttempt = 0;
  const unsigned long MIN_TRANSMISSION_GAP = 5000;

  if ((timeForTransmission || bufferNeedsTransmission) && (currentTime - lastTransmissionAttempt >= MIN_TRANSMISSION_GAP)) {

    SerialMonitor.println("=== TRANSMISSION TIME ===");
    lastTransmissionAttempt = currentTime;

    // Activate network if needed
    if (currentState == STATE_MEASUREMENT_ONLY) {
      SerialMonitor.println("Activating network for transmission...");
      if (activateNetworkForTransmission()) {
        currentState = STATE_NETWORK_ACTIVE;

        // KEY FEATURE: Update last payload with network info as soon as network is active
        delay(2000);  // Give network time to fully establish
        feedWatchdog();
        updateLastPayloadNetworkInfo();

      } else {
        SerialMonitor.println("Failed to activate network");
        return;
      }
    }

    // Handle MQTT connection
    if (currentState == STATE_NETWORK_ACTIVE || currentState == STATE_MQTT_CONNECTED) {
      if (!mqtt.connected()) {
        if (attemptMqttReconnection(currentTime)) {
          currentState = STATE_MQTT_CONNECTED;
        } else {
          SerialMonitor.println("MQTT connection failed - will retry later");
          return;
        }
      } else {
        currentState = STATE_MQTT_CONNECTED;
      }
    }

    // Transmit if MQTT is connected and we have data
    if (currentState == STATE_MQTT_CONNECTED && bufferIndex > 0) {
      transmitPayloads();
      lastTransmission = currentTime;

      // After successful transmission, consider deactivating network
      if (!shouldKeepNetworkActive()) {
        deactivateNetwork();
        currentState = STATE_MEASUREMENT_ONLY;
      }
    }
  }

  // Periodic time resync when network is active
  if (timeIsSynced && currentState != STATE_MEASUREMENT_ONLY && (currentTime - lastTimeSync >= TIME_SYNC_INTERVAL)) {
    SerialMonitor.println("=== PERIODIC TIME RESYNC ===");
    if (syncPreciseNetworkTime()) {
      lastTimeSync = currentTime;
    }
    feedWatchdog();
  }

  // MQTT loop only when connected
  if (currentState == STATE_MQTT_CONNECTED && mqtt.connected()) {
    mqtt.loop();
  }

  feedWatchdog();
  delay(1000);

  // Deep sleep decision
  if (shouldEnterDeepSleep()) {
    SerialMonitor.println("Conditions met for deep sleep");
    enterDeepSleep();
  }
}

// Function to update the last payload with current network parameters
void updateLastPayloadNetworkInfo() {
  if (bufferIndex == 0) {
    SerialMonitor.println("No payloads available to update with network info");
    return;
  }

  // Get the most recent payload (last one in buffer)
  int lastIndex = bufferIndex - 1;
  SensorPayload& lastPayload = rtc_payload_buffer[lastIndex];

  if (!lastPayload.valid) {
    SerialMonitor.println("Last payload is not valid - skipping network update");
    return;
  }

  SerialMonitor.printf("Updating payload %d with current network parameters...\n", lastPayload.payload_id);

  // Read current network signal information
  NetworkSignal currentSignal = readNetworkSignal();

  // Update the last payload with fresh network data
  lastPayload.signal_info = currentSignal;

  if (currentSignal.valid) {
    SerialMonitor.printf("Last payload updated - RSSI: %ddBm, CSQ: %d,%d, Operator: %s, Mode: %s\n",
                         currentSignal.rssi, currentSignal.csq_rssi, currentSignal.csq_qual,
                         currentSignal.operator_name.c_str(), currentSignal.network_mode.c_str());
  } else {
    SerialMonitor.println("Warning: Could not read valid network parameters");
  }
}

// Utility Functions
uint8_t decimalToBCD(uint8_t decimal) {
  return ((decimal / 10) << 4) | (decimal % 10);
}

BCDDateTime getCurrentBCDTime() {
  time_t now;
  if (timeIsSynced) {
    now = (millis() / 1000) + timeOffset;
  } else {
    now = time(nullptr);
  }

  struct tm* timeinfo = localtime(&now);

  BCDDateTime bcdTime;
  bcdTime.second = decimalToBCD(timeinfo->tm_sec);
  bcdTime.minute = decimalToBCD(timeinfo->tm_min);
  bcdTime.hour = decimalToBCD(timeinfo->tm_hour);
  bcdTime.day = decimalToBCD(timeinfo->tm_mday);
  bcdTime.month = decimalToBCD(timeinfo->tm_mon + 1);
  bcdTime.year = decimalToBCD(timeinfo->tm_year % 100);

  return bcdTime;
}

uint8_t calculateChecksum(uint8_t* data, int length) {
  uint16_t sum = 0;
  for (int i = 0; i < length; i++) {
    sum += data[i];
  }
  return sum & 0xFF;
}

bool syncPreciseNetworkTime() {
  SerialMonitor.println("Syncing time with cellular network...");

  modem.sendAT("+CLTS=1");
  feedWatchdog();
  if (modem.waitResponse(10000L) != 1) {
    SerialMonitor.println("Failed to enable network time sync");
    return false;
  }

  delay(2000);
  feedWatchdog();

  modem.sendAT("+CCLK?");
  String response = "";
  if (modem.waitResponse(10000L, response) == 1) {
    int startPos = response.indexOf('"');
    int endPos = response.indexOf('"', startPos + 1);

    if (startPos != -1 && endPos != -1) {
      String timeStr = response.substring(startPos + 1, endPos);

      if (timeStr.length() >= 17) {
        int year = 2000 + timeStr.substring(0, 2).toInt();
        int month = timeStr.substring(3, 5).toInt();
        int day = timeStr.substring(6, 8).toInt();
        int hour = timeStr.substring(9, 11).toInt();
        int minute = timeStr.substring(12, 14).toInt();
        int second = timeStr.substring(15, 17).toInt();

        struct tm networkTime;
        networkTime.tm_year = year - 1900;
        networkTime.tm_mon = month - 1;
        networkTime.tm_mday = day;
        networkTime.tm_hour = hour;
        networkTime.tm_min = minute;
        networkTime.tm_sec = second;
        networkTime.tm_isdst = -1;

        time_t networkEpoch = mktime(&networkTime);
        timeOffset = networkEpoch - (millis() / 1000);
        timeIsSynced = true;

        SerialMonitor.printf("Network time synced: %04d-%02d-%02d %02d:%02d:%02d\n",
                             year, month, day, hour, minute, second);
        return true;
      }
    }
  }

  SerialMonitor.println("Failed to sync network time");
  return false;
}

// Enhanced Network Signal Reading
NetworkSignal readNetworkSignal() {
  NetworkSignal signal;
  signal.valid = false;
  signal.rssi = -999;
  signal.ber = 99;
  signal.csq_rssi = 0;
  signal.csq_qual = 0;
  signal.operator_name = "Unknown";
  signal.network_mode = "Unknown";

  // Only read if network is active
  if (currentState == STATE_MEASUREMENT_ONLY) {
    SerialMonitor.println("Network not active - using default signal values");
    return signal;
  }

  // Get CSQ (Signal Quality)
  String response = "";
  modem.sendAT("+CSQ");
  if (modem.waitResponse(5000L, response) == 1) {
    int csqStart = response.indexOf("+CSQ: ") + 6;
    if (csqStart > 5) {
      int commaPos = response.indexOf(',', csqStart);
      if (commaPos > csqStart) {
        signal.csq_rssi = response.substring(csqStart, commaPos).toInt();
        signal.csq_qual = response.substring(commaPos + 1).toInt();

        // Convert CSQ to actual RSSI (dBm)
        if (signal.csq_rssi >= 2 && signal.csq_rssi <= 30) {
          signal.rssi = -113 + (signal.csq_rssi * 2);
        } else if (signal.csq_rssi == 31) {
          signal.rssi = -51;  // or higher
        }

        signal.ber = signal.csq_qual;
        signal.valid = true;
      }
    }
  }

  // Get Operator Name
  modem.sendAT("+COPS?");
  response = "";
  if (modem.waitResponse(5000L, response) == 1) {
    int nameStart = response.indexOf('"');
    if (nameStart >= 0) {
      int nameEnd = response.indexOf('"', nameStart + 1);
      if (nameEnd > nameStart) {
        signal.operator_name = response.substring(nameStart + 1, nameEnd);
      }
    }
  }

  // Get Network Registration Info
  modem.sendAT("+CREG?");
  response = "";
  if (modem.waitResponse(5000L, response) == 1) {
    if (response.indexOf("+CREG: ") >= 0) {
      // Parse network registration status
      int statusPos = response.lastIndexOf(',');
      if (statusPos > 0) {
        int status = response.substring(statusPos - 1, statusPos).toInt();
        switch (status) {
          case 1: signal.network_mode = "Home"; break;
          case 2: signal.network_mode = "Searching"; break;
          case 3: signal.network_mode = "Denied"; break;
          case 5: signal.network_mode = "Roaming"; break;
          default: signal.network_mode = "Unknown"; break;
        }
      }
    }
  }

  return signal;
}

// Network Management Functions
bool activateNetworkForTransmission() {
  SerialMonitor.println("=== ACTIVATING NETWORK ===");

  setupModemAndNetwork();
  feedWatchdog();

  if (networkConnected) {
    SerialMonitor.println("Network activated successfully");
    return true;
  } else {
    SerialMonitor.println("Failed to activate network");
    return false;
  }
}

void deactivateNetwork() {
  SerialMonitor.println("=== DEACTIVATING NETWORK ===");

  if (mqtt.connected()) {
    mqtt.disconnect();
    delay(500);
  }

  // Disconnect GPRS
  modem.gprsDisconnect();
  delay(1000);

  // Power down modem
  modem.poweroff();
  delay(2000);

  digitalWrite(MODEM_POWER_ON, LOW);

  networkConnected = false;
  timeIsSynced = false;

  SerialMonitor.println("Network deactivated - entering measurement-only mode");
}

bool shouldKeepNetworkActive() {
  // Keep network active if we have untransmitted data
  for (int i = 0; i < bufferIndex; i++) {
    if (rtc_payload_buffer[i].valid && !rtc_payload_buffer[i].transmitted) {
      return true;
    }
  }
  return false;
}

// Improved MQTT reconnection with backoff
bool attemptMqttReconnection(unsigned long currentTime) {
  // Implement exponential backoff
  if (currentTime - lastMqttConnectAttempt < MQTT_RECONNECT_DELAY) {
    return false;  // Too soon to retry
  }

  if (mqttReconnectAttempts >= MAX_MQTT_RECONNECT_ATTEMPTS) {
    // Reset attempts after a longer delay
    if (currentTime - lastMqttConnectAttempt > (MQTT_RECONNECT_DELAY * 4)) {
      mqttReconnectAttempts = 0;
      SerialMonitor.println("Resetting MQTT reconnection attempts");
    } else {
      return false;
    }
  }

  SerialMonitor.printf("MQTT reconnection attempt %d/%d\n", mqttReconnectAttempts + 1, MAX_MQTT_RECONNECT_ATTEMPTS);

  // Check if broker is reachable
  if (!modem.isGprsConnected()) {
    SerialMonitor.println("GPRS not connected - reconnecting...");
    if (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
      SerialMonitor.println("GPRS reconnection failed");
      mqttReconnectAttempts++;
      lastMqttConnectAttempt = currentTime;
      return false;
    }
  }

  // Attempt MQTT connection
  mqtt.setServer(broker, 1883);
  String clientId = String(deviceName) + "_" + String(random(0xffff), HEX);

  bool connected = mqtt.connect(clientId.c_str(), mqtt_user, mqtt_pass);
  feedWatchdog();

  lastMqttConnectAttempt = currentTime;

  if (connected) {
    SerialMonitor.println("MQTT reconnected successfully!");
    mqttReconnectAttempts = 0;  // Reset counter on success
    return true;
  } else {
    SerialMonitor.printf("MQTT reconnection failed, rc=%d\n", mqtt.state());
    mqttReconnectAttempts++;
    return false;
  }
}

// Enhanced measurement function with AM2305 and offline network defaults
void takeMeasurement() {
  SerialMonitor.println("=== TAKING MEASUREMENT ===");
  SerialMonitor.printf("Current buffer index: %d\n", bufferIndex);
  feedWatchdog();

  // Buffer management
  if (bufferIndex >= PAYLOAD_BUFFER_SIZE) {
    SerialMonitor.println("Buffer full! Managing buffer...");
    if (currentState != STATE_MEASUREMENT_ONLY) {
      transmitPayloads();
    } else {
      // Drop oldest measurement if network not available
      for (int i = 0; i < PAYLOAD_BUFFER_SIZE - 1; i++) {
        rtc_payload_buffer[i] = rtc_payload_buffer[i + 1];
      }
      bufferIndex = PAYLOAD_BUFFER_SIZE - 1;
      SerialMonitor.println("Dropped oldest measurement to make room");
    }
  }

  // Create new payload
  SensorPayload& payload = rtc_payload_buffer[bufferIndex];

  uint32_t currentTime;
  if (timeIsSynced) {
    currentTime = (millis() / 1000) + timeOffset;
  } else {
    currentTime = time(nullptr);
  }

  payload.timestamp = currentTime;
  payload.measured_time = currentTime;
  payload.transmitted_time = 0;
  payload.payload_id = current_payload_id++;
  payload.transmitted = false;

  feedWatchdog();

  // Read AM2305 sensor data
  float temp = dht.readTemperature();
  float humid = dht.readHumidity();

  if (isnan(temp) || isnan(humid)) {
    SerialMonitor.println("AM2305 reading failed, retrying...");
    delay(2000);
    feedWatchdog();
    temp = dht.readTemperature();
    humid = dht.readHumidity();
  }

  // Read battery data
  float inputVoltage = readBatteryVoltage();
  int batteryPercent = getBatteryPercentage(inputVoltage);

  // Set offline defaults for network data during measurement
  // Network data will be updated for the last payload when transmission occurs
  payload.signal_info.valid = false;
  payload.signal_info.rssi = -999;
  payload.signal_info.ber = 99;
  payload.signal_info.csq_rssi = 99;
  payload.signal_info.csq_qual = 99;
  payload.signal_info.operator_name = "Offline";
  payload.signal_info.network_mode = "Measurement_Mode";

  payload.temperature = temp;
  payload.humidity = humid;
  payload.battery_voltage = inputVoltage;
  payload.battery_percentage = batteryPercent;
  payload.valid = !isnan(payload.temperature) && !isnan(payload.humidity) && payload.temperature > -40 && payload.temperature < 80 && payload.humidity >= 0 && payload.humidity <= 100 && payload.battery_voltage > 0 && payload.battery_voltage < 5.0;

  if (payload.valid) {
    bufferIndex++;

    SerialMonitor.printf("AM2305 measurement %d stored: T=%.1f°C, H=%.1f%%, V=%.2fV, B=%d%% (Network: Offline)\n",
                         payload.payload_id, payload.temperature, payload.humidity,
                         payload.battery_voltage, payload.battery_percentage);

    displayEnhancedPayload(payload);
  } else {
    SerialMonitor.println("Invalid AM2305 readings! Skipping measurement.");
  }
}

// Enhanced BCD frame creation with network data
void createEnhancedBCDFrame(SensorPayload& payload, uint8_t* frame, int& frameLength) {
  frameLength = 0;

  frame[frameLength++] = FRAME_START;
  frame[frameLength++] = DEVICE_TYPE;

  // Device ID encoding
  uint32_t deviceId = ENCODED_DEVICE_ID;
  uint8_t digits[7];
  for (int i = 6; i >= 0; i--) {
    digits[i] = deviceId % 10;
    deviceId /= 10;
  }

  frame[frameLength++] = (digits[6] << 4) | digits[5];
  frame[frameLength++] = (digits[4] << 4) | digits[3];
  frame[frameLength++] = (digits[2] << 4) | digits[1];
  frame[frameLength++] = (digits[0] << 4) | 0x0;
  frame[frameLength++] = 0x00;
  frame[frameLength++] = 0x00;
  frame[frameLength++] = 0x00;

  frame[frameLength++] = CONTROL_CODE_NORMAL;

  int dataLengthPos = frameLength++;
  int dataStart = frameLength;

  frame[frameLength++] = 0x90;
  frame[frameLength++] = 0x1F;
  frame[frameLength++] = payload.payload_id & 0xFF;

  // Temperature
  uint16_t tempScaled = (uint16_t)(abs(payload.temperature) * 10);
  frame[frameLength++] = decimalToBCD(tempScaled % 100);
  frame[frameLength++] = decimalToBCD(tempScaled / 100);
  if (payload.temperature < 0) {
    frame[frameLength - 1] |= 0x80;
  }

  // Humidity
  uint16_t humidScaled = (uint16_t)(payload.humidity * 10);
  frame[frameLength++] = decimalToBCD(humidScaled % 100);
  frame[frameLength++] = decimalToBCD(humidScaled / 100);

  // Battery voltage
  uint16_t voltageScaled = (uint16_t)(payload.battery_voltage * 100);
  frame[frameLength++] = decimalToBCD(voltageScaled % 100);
  frame[frameLength++] = decimalToBCD(voltageScaled / 100);

  // Battery percentage
  frame[frameLength++] = decimalToBCD(payload.battery_percentage);

  // Network signal data
  if (payload.signal_info.valid) {
    // RSSI (convert to positive value for BCD)
    uint8_t rssiValue = (uint8_t)abs(payload.signal_info.rssi);
    frame[frameLength++] = decimalToBCD(rssiValue % 100);
    frame[frameLength++] = decimalToBCD(rssiValue / 100);

    // CSQ values
    frame[frameLength++] = decimalToBCD(payload.signal_info.csq_rssi);
    frame[frameLength++] = decimalToBCD(payload.signal_info.csq_qual);
  } else {
    // Default values when network not active
    frame[frameLength++] = 0x99;  // Invalid marker
    frame[frameLength++] = 0x99;
    frame[frameLength++] = 0x99;
    frame[frameLength++] = 0x99;
  }

  // Timestamp
  BCDDateTime bcdTime = getCurrentBCDTime();
  frame[frameLength++] = bcdTime.second;
  frame[frameLength++] = bcdTime.minute;
  frame[frameLength++] = bcdTime.hour;
  frame[frameLength++] = bcdTime.day;
  frame[frameLength++] = bcdTime.month;
  frame[frameLength++] = bcdTime.year;

  frame[frameLength++] = 0x00;
  frame[frameLength++] = 0xFF;

  frame[dataLengthPos] = frameLength - dataStart;

  uint8_t checksum = calculateChecksum(&frame[1], frameLength - 1);
  frame[frameLength++] = checksum;
  frame[frameLength++] = FRAME_END;
}

// Enhanced transmission function with network signal data
void transmitPayloads() {
  static bool transmissionInProgress = false;

  if (transmissionInProgress) {
    SerialMonitor.println("Transmission already in progress, skipping duplicate call");
    return;
  }

  transmissionInProgress = true;

  SerialMonitor.println("=== TRANSMISSION STARTING ===");
  feedWatchdog();

  if (!mqtt.connected()) {
    SerialMonitor.println("MQTT not connected, attempting to connect...");
    if (!attemptMqttReconnection(millis())) {
      SerialMonitor.println("MQTT connection failed, skipping transmission");
      transmissionInProgress = false;
      return;
    }
  }

  SerialMonitor.printf("Checking %d payloads in buffer for transmission...\n", bufferIndex);

  int transmitted = 0;
  int skipped = 0;
  int alreadySent = 0;

  for (int i = 0; i < bufferIndex; i++) {
    feedWatchdog();
    if (rtc_payload_buffer[i].valid) {
      if (rtc_payload_buffer[i].transmitted) {
        alreadySent++;
        SerialMonitor.printf("Payload %d already transmitted, skipping\n", rtc_payload_buffer[i].payload_id);
      } else {
        SerialMonitor.printf("Transmitting payload %d...\n", rtc_payload_buffer[i].payload_id);
        if (transmitEnhancedBCDFrame(rtc_payload_buffer[i])) {
          transmitted++;
        }
        feedWatchdog();
        delay(500);
      }
    } else {
      skipped++;
    }
  }

  SerialMonitor.printf("Transmission complete: %d transmitted, %d already sent, %d skipped\n",
                       transmitted, alreadySent, skipped);

  if (transmitted > 0) {
    bool allTransmitted = true;
    for (int i = 0; i < bufferIndex; i++) {
      if (rtc_payload_buffer[i].valid && !rtc_payload_buffer[i].transmitted) {
        allTransmitted = false;
        break;
      }
    }

    if (allTransmitted) {
      bufferIndex = 0;
      SerialMonitor.println("All payloads transmitted - buffer cleared");
    } else {
      SerialMonitor.printf("Some payloads not transmitted - buffer retained (%d payloads)\n", bufferIndex);
    }
  }

  transmissionInProgress = false;
}

// Enhanced BCD frame transmission with network data
bool transmitEnhancedBCDFrame(SensorPayload& payload) {
  if (payload.transmitted) {
    SerialMonitor.printf("Frame ID %d already transmitted, skipping\n", payload.payload_id);
    return true;
  }

  uint32_t transmissionTime;
  if (timeIsSynced) {
    transmissionTime = (millis() / 1000) + timeOffset;
  } else {
    transmissionTime = time(nullptr);
  }
  payload.transmitted_time = transmissionTime;

  SerialMonitor.printf("Preparing to send Enhanced Frame ID %d...\n", payload.payload_id);
  feedWatchdog();

  uint8_t protocolFrame[80];  // Increased size for network data
  int frameLength;
  createEnhancedBCDFrame(payload, protocolFrame, frameLength);

  String frameHex = "";
  for (int i = 0; i < frameLength; i++) {
    if (i > 0) frameHex += " ";
    char hex[3];
    sprintf(hex, "%02X", protocolFrame[i]);
    frameHex += hex;
  }

  // Enhanced payload with network data
  String enhancedPayload = frameHex + "," + String(payload.payload_id) + "," + String(payload.measured_time) + "," + String(payload.transmitted_time) + "," + String(payload.battery_voltage, 2) + "," + String(payload.battery_percentage);

  if (payload.signal_info.valid) {
    enhancedPayload += "," + String(payload.signal_info.rssi) + "," + String(payload.signal_info.csq_rssi) + "," + String(payload.signal_info.csq_qual) + "," + payload.signal_info.operator_name + "," + payload.signal_info.network_mode;
  } else {
    enhancedPayload += ",-999,99,99," + payload.signal_info.operator_name + "," + payload.signal_info.network_mode;
  }

  String topic = String(bcd_topic_base) + "/" + String(payload.payload_id);

  SerialMonitor.printf("Publishing to topic: %s\n", topic.c_str());
  SerialMonitor.printf("Enhanced payload length: %d bytes\n", enhancedPayload.length());

  feedWatchdog();

  if (!mqtt.connected()) {
    SerialMonitor.println("MQTT disconnected during transmission attempt");
    return false;
  }

  bool success = mqtt.publish(topic.c_str(), enhancedPayload.c_str(), false);
  feedWatchdog();

  if (success) {
    payload.transmitted = true;
    SerialMonitor.printf("Enhanced Frame ID %d transmitted successfully\n", payload.payload_id);
    return true;
  } else {
    SerialMonitor.printf("Frame ID %d transmission failed (MQTT state: %d)\n",
                         payload.payload_id, mqtt.state());
    return false;
  }
}

// Enhanced serial commands with network control
void handleSerialCommands() {
  if (SerialMonitor.available()) {
    String command = SerialMonitor.readString();
    command.trim();

    if (command == "measure" || command == "m") {
      SerialMonitor.println("=== MANUAL MEASUREMENT ===");
      takeMeasurement();
    } else if (command == "transmit" || command == "t") {
      SerialMonitor.println("=== MANUAL TRANSMISSION ===");
      if (currentState == STATE_MEASUREMENT_ONLY) {
        SerialMonitor.println("Activating network for transmission...");
        if (activateNetworkForTransmission()) {
          currentState = STATE_NETWORK_ACTIVE;
          delay(2000);
          updateLastPayloadNetworkInfo();
        }
      }
      if (currentState != STATE_MEASUREMENT_ONLY) {
        transmitPayloads();
      }
    } else if (command == "network_on" || command == "non") {
      SerialMonitor.println("=== MANUAL NETWORK ACTIVATION ===");
      if (currentState == STATE_MEASUREMENT_ONLY) {
        if (activateNetworkForTransmission()) {
          currentState = STATE_NETWORK_ACTIVE;
          SerialMonitor.println("Network activated successfully");
        } else {
          SerialMonitor.println("Network activation failed");
        }
      } else {
        SerialMonitor.println("Network already active");
      }
    } else if (command == "network_off" || command == "noff") {
      SerialMonitor.println("=== MANUAL NETWORK DEACTIVATION ===");
      if (currentState != STATE_MEASUREMENT_ONLY) {
        deactivateNetwork();
        currentState = STATE_MEASUREMENT_ONLY;
        SerialMonitor.println("Network deactivated - entering measurement-only mode");
      } else {
        SerialMonitor.println("Network already inactive");
      }
    } else if (command == "update_last" || command == "ul") {
      SerialMonitor.println("=== MANUAL LAST PAYLOAD NETWORK UPDATE ===");
      if (currentState == STATE_MEASUREMENT_ONLY) {
        SerialMonitor.println("Network not active - activate first with 'non' command");
      } else {
        updateLastPayloadNetworkInfo();
      }
    } else if (command == "signal" || command == "sig") {
      SerialMonitor.println("=== SIGNAL INFORMATION ===");
      if (currentState == STATE_MEASUREMENT_ONLY) {
        SerialMonitor.println("Network not active - activate first with 'non' command");
      } else {
        NetworkSignal signal = readNetworkSignal();
        if (signal.valid) {
          SerialMonitor.printf("RSSI: %ddBm\n", signal.rssi);
          SerialMonitor.printf("CSQ: %d,%d\n", signal.csq_rssi, signal.csq_qual);
          SerialMonitor.printf("Operator: %s\n", signal.operator_name.c_str());
          SerialMonitor.printf("Mode: %s\n", signal.network_mode.c_str());
        } else {
          SerialMonitor.println("Failed to read signal information");
        }
      }
    } else if (command == "status" || command == "s") {
      displaySystemStatus();
    } else if (command == "clear" || command == "c") {
      bufferIndex = 0;
      SerialMonitor.println("Buffer cleared manually");
    } else if (command == "calibrate" || command == "cal") {
      calibrateBatteryVoltage();
    } else if (command == "battery" || command == "b") {
      float voltage = readBatteryVoltage();
      int percentage = getBatteryPercentage(voltage);
      SerialMonitor.printf("Battery: %.3fV (%d%%)\n", voltage, percentage);
    } else if (command == "help" || command == "h") {
      SerialMonitor.println("=== ENHANCED COMMAND LIST ===");
      SerialMonitor.println("m/measure     - Take measurement now");
      SerialMonitor.println("t/transmit    - Transmit data now (activates network if needed)");
      SerialMonitor.println("non/network_on - Manually activate network");
      SerialMonitor.println("noff/network_off - Manually deactivate network");
      SerialMonitor.println("ul/update_last - Update last payload with network data");
      SerialMonitor.println("sig/signal    - Show network signal info");
      SerialMonitor.println("s/status      - Show system status");
      SerialMonitor.println("c/clear       - Clear buffer");
      SerialMonitor.println("b/battery     - Show battery voltage");
      SerialMonitor.println("cal/calibrate - Calibrate battery voltage");
      SerialMonitor.println("h/help        - Show this help");
      SerialMonitor.println("=============================");
    } else {
      SerialMonitor.println("Unknown command. Type 'h' or 'help' for available commands.");
    }
  }
}

// Utility functions
const char* getStateString(SystemState state) {
  switch (state) {
    case STATE_MEASUREMENT_ONLY: return "MEASUREMENT_ONLY";
    case STATE_NETWORK_ACTIVE: return "NETWORK_ACTIVE";
    case STATE_MQTT_CONNECTED: return "MQTT_CONNECTED";
    default: return "UNKNOWN";
  }
}

void displayEnhancedPayload(SensorPayload& payload) {
  SerialMonitor.println("=== ENHANCED PAYLOAD DATA ===");
  SerialMonitor.printf("Payload ID: %d\n", payload.payload_id);
  SerialMonitor.printf("Temperature (AM2305): %.1f°C\n", payload.temperature);
  SerialMonitor.printf("Humidity (AM2305): %.1f%%\n", payload.humidity);
  SerialMonitor.printf("Battery: %.2fV (%d%%)\n", payload.battery_voltage, payload.battery_percentage);

  if (payload.signal_info.valid) {
    SerialMonitor.printf("Network Signal: %ddBm (CSQ: %d,%d)\n",
                         payload.signal_info.rssi, payload.signal_info.csq_rssi, payload.signal_info.csq_qual);
    SerialMonitor.printf("Operator: %s, Mode: %s\n",
                         payload.signal_info.operator_name.c_str(), payload.signal_info.network_mode.c_str());
  } else {
    SerialMonitor.printf("Network Signal: %s (%s mode)\n",
                         payload.signal_info.operator_name.c_str(), payload.signal_info.network_mode.c_str());
  }

  SerialMonitor.printf("Valid: %s, Transmitted: %s\n",
                       payload.valid ? "YES" : "NO", payload.transmitted ? "YES" : "NO");
  SerialMonitor.println("==============================");
}

void displaySystemStatus() {
  SerialMonitor.println("=== ENHANCED SYSTEM STATUS ===");
  SerialMonitor.printf("Mode: %s\n", mode_name);
  SerialMonitor.printf("Sensor: AM2305 (3-wire)\n");
  SerialMonitor.printf("System State: %s\n", getStateString(currentState));
  SerialMonitor.printf("Boot count: %d\n", bootCount);
  SerialMonitor.printf("Current payload ID: %d\n", current_payload_id);
  SerialMonitor.printf("Buffer: %d/%d payloads\n", bufferIndex, PAYLOAD_BUFFER_SIZE);
  SerialMonitor.printf("Network: %s\n", networkConnected ? "Connected" : "Disconnected");
  SerialMonitor.printf("MQTT: %s", mqtt.connected() ? "Connected" : "Disconnected");
  if (!mqtt.connected() && mqttReconnectAttempts > 0) {
    SerialMonitor.printf(" (Attempts: %d/%d)", mqttReconnectAttempts, MAX_MQTT_RECONNECT_ATTEMPTS);
  }
  SerialMonitor.println();
  SerialMonitor.printf("Time synced: %s\n", timeIsSynced ? "YES" : "NO");

  float inputVoltage = readBatteryVoltage();
  int batteryPercent = getBatteryPercentage(inputVoltage);
  SerialMonitor.printf("Battery: %.2fV (%d%%)\n", inputVoltage, batteryPercent);

  // Show current signal if network is active
  if (currentState != STATE_MEASUREMENT_ONLY) {
    NetworkSignal signal = readNetworkSignal();
    if (signal.valid) {
      SerialMonitor.printf("Signal: %ddBm, CSQ: %d,%d, Op: %s\n",
                           signal.rssi, signal.csq_rssi, signal.csq_qual, signal.operator_name.c_str());
    }
  }

  if (bufferIndex > 0) {
    SerialMonitor.printf("Last payload network status: %s\n",
                         rtc_payload_buffer[bufferIndex - 1].signal_info.valid ? "Updated" : "Offline");
  }

  SerialMonitor.println("===============================");
}

void initializeBasicTime() {
  struct tm tm;
  tm.tm_year = 2025 - 1900;
  tm.tm_mon = 7;
  tm.tm_mday = 16;
  tm.tm_hour = 12;
  tm.tm_min = 0;
  tm.tm_sec = 0;
  tm.tm_isdst = 0;
  time_t t = mktime(&tm);
}

void setupModemAndNetwork() {
  setupModem();
  SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
  delay(3000);
  feedWatchdog();

  SerialMonitor.println("Initializing modem...");
  modem.restart();
  feedWatchdog();

  String modemInfo = modem.getModemInfo();
  SerialMonitor.print("Modem Info: ");
  SerialMonitor.println(modemInfo);
  feedWatchdog();

#if TINY_GSM_USE_GPRS
  if (GSM_PIN && modem.getSimStatus() != 3) {
    modem.simUnlock(GSM_PIN);
    feedWatchdog();
  }
#endif

  SerialMonitor.print("Waiting for network...");
  if (!modem.waitForNetwork()) {
    SerialMonitor.println(" fail");
    return;
  }
  SerialMonitor.println(" success");

  if (modem.isNetworkConnected()) {
    SerialMonitor.println("Network connected");
    networkConnected = true;
  }

  SerialMonitor.print("Connecting to GPRS...");
  if (!modem.gprsConnect(apn, gprsUser, gprsPass)) {
    SerialMonitor.println(" fail");
    return;
  }
  SerialMonitor.println(" success");

  mqtt.setServer(broker, 1883);

  if (syncPreciseNetworkTime()) {
    lastTimeSync = millis();
  }
}

// Battery and system management functions
void initializeBatteryADC() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
}

float readBatteryVoltage() {
  for (int i = 0; i < 3; i++) {
    analogRead(BATTERY_ADC_PIN);
    delay(10);
  }

  float readings[3];
  for (int i = 0; i < 3; i++) {
    uint32_t adc_sum = 0;
    for (int j = 0; j < 10; j++) {
      adc_sum += analogRead(BATTERY_ADC_PIN);
      delay(5);
    }

    float adc_voltage = ((float)(adc_sum / 10) / ADC_RESOLUTION) * ADC_VREF;
    readings[i] = (adc_voltage * VOLTAGE_DIVIDER_RATIO);
    if (i < 2) delay(50);
  }

  float distances[3] = {
    abs(readings[0] - readings[1]) + abs(readings[0] - readings[2]),
    abs(readings[1] - readings[0]) + abs(readings[1] - readings[2]),
    abs(readings[2] - readings[0]) + abs(readings[2] - readings[1])
  };

  int outlier = (distances[0] > distances[1]) ? ((distances[0] > distances[2]) ? 0 : 2) : ((distances[1] > distances[2]) ? 1 : 2);

  float result = (readings[0] + readings[1] + readings[2] - readings[outlier]) / 2.0;
  return result + 0.2;
}

int getBatteryPercentage(float voltage) {
  const float BATTERY_MAX = 4.20;
  const float BATTERY_MIN = 3.20;

  if (voltage >= BATTERY_MAX) return 100;
  if (voltage <= BATTERY_MIN) return 0;

  float percentage;

  if (voltage > 4.0) {
    percentage = 80 + (voltage - 4.0) * 100;
  } else if (voltage > 3.8) {
    percentage = 40 + (voltage - 3.8) * 200;
  } else if (voltage > 3.6) {
    percentage = 20 + (voltage - 3.6) * 100;
  } else if (voltage > 3.4) {
    percentage = 5 + (voltage - 3.4) * 75;
  } else {
    percentage = (voltage - BATTERY_MIN) * 25;
  }

  if (percentage > 100) percentage = 100;
  if (percentage < 0) percentage = 0;

  return (int)percentage;
}

void calibrateBatteryVoltage() {
  SerialMonitor.println("=== BATTERY VOLTAGE CALIBRATION ===");
  SerialMonitor.println("Taking 20 readings...");

  float total = 0;
  for (int i = 0; i < 20; i++) {
    float voltage = readBatteryVoltage();
    total += voltage;
    SerialMonitor.printf("Reading %d: %.3fV\n", i + 1, voltage);
    delay(500);
    feedWatchdog();
  }

  float average = total / 20;
  SerialMonitor.printf("Average: %.3fV\n", average);
}

void initializeWatchdog() {
  if (watchdogInitialized) return;

  esp_task_wdt_config_t twdt_config = {
    .timeout_ms = WDT_TIMEOUT * 1000,
    .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
    .trigger_panic = true
  };

  if (esp_task_wdt_init(&twdt_config) == ESP_OK && esp_task_wdt_add(NULL) == ESP_OK) {
    watchdogInitialized = true;
    SerialMonitor.printf("Watchdog initialized: %d second timeout\n", WDT_TIMEOUT);
  }
}

void feedWatchdog() {
  if (watchdogInitialized) {
    esp_task_wdt_reset();
  }
}

void handleWakeUp() {
  ++bootCount;
  esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();

  SerialMonitor.printf("Boot %d, Wake reason: %d, Buffer: %d payloads\n",
                       bootCount, wakeup_reason, bufferIndex);

  networkConnected = false;
  timeIsSynced = false;
}

bool shouldEnterDeepSleep() {
#ifdef DEVELOPMENT_MODE
  return false;
#endif

  unsigned long currentTime = millis();
  unsigned long timeToNextMeasurement = (MEASUREMENT_INTERVAL * 1000UL) - (currentTime - lastMeasurement);

  bool bufferHasRoom = (bufferIndex < PAYLOAD_BUFFER_SIZE);
  bool allTransmitted = true;

  if (bufferIndex > 0) {
    for (int i = 0; i < bufferIndex; i++) {
      if (rtc_payload_buffer[i].valid && !rtc_payload_buffer[i].transmitted) {
        allTransmitted = false;
        break;
      }
    }
  }

  return (bufferHasRoom || allTransmitted) && (timeToNextMeasurement > 120000) && (currentState == STATE_MEASUREMENT_ONLY);
}

void enterDeepSleep() {
  SerialMonitor.println("=== ENTERING DEEP SLEEP ===");

  unsigned long currentTime = millis();
  unsigned long timeToNextMeasurement = (MEASUREMENT_INTERVAL * 1000UL) - (currentTime - lastMeasurement);
  unsigned long sleepTime = (timeToNextMeasurement - 30000) / 1000;

  if (sleepTime < 60) {
    SerialMonitor.println("Sleep time too short");
    return;
  }

  // Ensure network is deactivated
  if (currentState != STATE_MEASUREMENT_ONLY) {
    deactivateNetwork();
  }

  if (watchdogInitialized) {
    esp_task_wdt_delete(NULL);
    esp_task_wdt_deinit();
    watchdogInitialized = false;
  }

  esp_sleep_enable_timer_wakeup(sleepTime * 1000000ULL);
  SerialMonitor.printf("Sleeping for %lu seconds\n", sleepTime);
  SerialMonitor.flush();

  esp_deep_sleep_start();
}