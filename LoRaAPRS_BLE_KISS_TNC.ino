/*
  LoRa APRS BLE-KISS TNC starter sketch
  Target: Heltec WiFi LoRa 32 V3 / compatible ESP32-S3 + SX1262 board

  Arduino IDE libraries:
    - RadioLib (jgromes)
    - Adafruit GFX Library
    - Adafruit SSD1306
    - BLE API bundled with ESP32 Arduino Core 4.x (no separate NimBLE-Arduino)

  Board: Heltec WiFi LoRa 32 (V3), USB CDC On Boot: enabled

  This is an editable bring-up scaffold. The BLE side uses the standard
  BLE KISS service; KISS AX.25 UI frames are converted to/from the
  LoRa-APRS payload format (3-byte marker + TNC2 text). An ATGM336H on UART1
  GPIO4/5 provides the GPS position/time display and optional SmartBeaconing.
*/

#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <BLE.h>
#include <Preferences.h>
#include "esp_sleep.h"

#define DEBUG_SERIAL 1
#define FIRMWARE_BUILD "2026-12-09.7"

#if DEBUG_SERIAL
  #define DBG_PRINT(...) Serial.print(__VA_ARGS__)
  #define DBG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DBG_PRINT(...) do {} while (0)
  #define DBG_PRINTF(...) do {} while (0)
#endif

// Heltec WiFi LoRa 32 V3 pin map. Confirm against the board revision.
static constexpr int PIN_LORA_CS   = 8;
static constexpr int PIN_LORA_DIO1 = 14;
static constexpr int PIN_LORA_RST  = 12;
static constexpr int PIN_LORA_BUSY = 13;
static constexpr int PIN_LORA_SCK  = 9;
static constexpr int PIN_LORA_MISO = 11;
static constexpr int PIN_LORA_MOSI = 10;
static constexpr int PIN_VEXT      = 36; // active LOW
static constexpr int PIN_OLED_SDA  = 17;
static constexpr int PIN_OLED_SCL  = 18;
static constexpr int PIN_OLED_RST  = 21;
static constexpr int PIN_PRG       = 0;
static constexpr int PIN_BATTERY_ADC = 1;
static constexpr int PIN_BATTERY_ADC_CTRL = 37;
static constexpr int PIN_GPS_RX = 4; // ATGM336H TX -> ESP32-S3 UART1 RX
static constexpr int PIN_GPS_TX = 5; // optional ESP32-S3 UART1 TX -> GPS RX
static constexpr uint32_t GPS_BAUD = 9600;

static uint32_t blePairingPin = 0; // derived from this board's public BLE address
static constexpr char BLE_NAME[] = "LoRa-APRS-KISS";

static constexpr float LORA_FREQUENCY_MHZ = 433.775;
static constexpr float LORA_BANDWIDTH_KHZ = 125.0;
static constexpr uint8_t LORA_SPREADING_FACTOR = 12;
static constexpr uint8_t LORA_CODING_RATE = 5; // RadioLib denominator: 4/5
static constexpr int8_t LORA_TX_POWER_DBM = 10; // Conservative starting value
static constexpr size_t MAX_RADIO_PACKET = 240;

// BLE KISS API UUIDs: app writes TX; TNC notifies RX.
static BLEUUID KISS_SERVICE_UUID("00000001-BA2A-46C9-AE49-01B0961F68BB");
static BLEUUID KISS_TX_UUID     ("00000002-BA2A-46C9-AE49-01B0961F68BB"); // phone -> TNC
static BLEUUID KISS_RX_UUID     ("00000003-BA2A-46C9-AE49-01B0961F68BB"); // TNC -> phone

static SX1262 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO1,
                                 PIN_LORA_RST, PIN_LORA_BUSY);
static Adafruit_SSD1306 display(128, 64, &Wire, PIN_OLED_RST);
static HardwareSerial GPSSerial(1);
static BLECharacteristic bleTx;
static BLEServer bleServer;
static volatile bool bleConnected = false;
static volatile bool radioPacketPending = false;
static volatile bool radioTxDone = false;
static volatile bool radioTxActive = false;

// KISS framing: FEND, port/command, escaped data, FEND.
static constexpr uint8_t KISS_FEND = 0xC0;
static constexpr uint8_t KISS_FESC = 0xDB;
static constexpr uint8_t KISS_TFEND = 0xDC;
static constexpr uint8_t KISS_TFESC = 0xDD;
static uint8_t kissBuffer[300];
static size_t kissLength = 0;
static bool kissInFrame = false;
static bool kissEscape = false;
static char statusLine[24] = "Starting";
static uint32_t lastDisplayUpdate = 0;
static uint32_t lastBatteryRead = 0;
static uint32_t lastBatteryLog = 0;
static uint32_t lastButtonChange = 0;
static uint32_t prgPressStarted = 0;
static bool prgLongActionDone = false;
static uint8_t displayPage = 1;
static char gpsNmeaLine[100];
static size_t gpsNmeaLength = 0;
static bool gpsFix = false;
static double gpsLatitude = 0.0;
static double gpsLongitude = 0.0;
static double gpsSpeedKmh = 0.0;
static double gpsCourseDegrees = 0.0;
static uint8_t gpsSatellites = 0;
static uint32_t lastGpsSatelliteAt = 0;
static char gpsUtc[9] = "--:--:--";
static uint32_t lastGpsFixAt = 0;
static uint32_t gpsBytesReceived = 0;
static uint32_t gpsLinesReceived = 0;
static uint32_t gpsRmcCount = 0;
static uint32_t gpsLastRmcAt = 0;
static char gpsRmcStatus = '?';
static char lastGpsNmeaLine[100] = "";
static char serialCommand[256];
static size_t serialCommandLength = 0;
static bool shutdownPending = false;
static bool batterySenseActiveHigh = false;
static bool previousPrgState = HIGH;
static float batteryVoltage = 0.0f;
static uint8_t batteryPercent = 0;
static bool batteryDetected = false;
static String recentTxTnc2[4];
static uint32_t recentTxAt[4] = {};
static uint8_t recentTxNext = 0;
static bool radioReady = false;
static bool trackerEnabled = false;
static bool trackerHasBeaconed = false;
static bool trackerHasAttempted = false;
static uint32_t trackerLastBeaconAt = 0;
static uint32_t trackerLastAttemptAt = 0;
static uint32_t trackerPositionBeaconCount = 0;
static double trackerLastBeaconCourse = 0.0;
static constexpr char TRACKER_DEST_PATH[] = "APZ8HC,WIDE1-1";
static constexpr char TRACKER_CALL_DEFAULT[] = "N0CALL-15";
static constexpr char TRACKER_BEACON_TEXT_DEFAULT[] = "Chris, H44, $volt, $prozent";
static constexpr char TRACKER_STATUS_TEXT_DEFAULT[] = "LoRa HeltecV3 Tracker mit BLE TNC";
static String trackerCall = TRACKER_CALL_DEFAULT;
static String trackerBeaconText = TRACKER_BEACON_TEXT_DEFAULT;
static String trackerStatusText = TRACKER_STATUS_TEXT_DEFAULT;
static constexpr uint32_t TRACKER_SLOW_RATE_MS = 15UL * 60UL * 1000UL;
static constexpr uint32_t TRACKER_FAST_RATE_MS = 60UL * 1000UL;
static constexpr float TRACKER_LOW_SPEED_KMH = 15.0f;
static constexpr float TRACKER_HIGH_SPEED_KMH = 60.0f;
static constexpr float TRACKER_TURN_ANGLE_DEG = 66.0f;
static constexpr float TRACKER_TURN_SLOPE = 255.0f;
static constexpr uint32_t TRACKER_TURN_TIME_MS = 20UL * 1000UL;
static constexpr uint32_t TRACKER_RETRY_MS = 5UL * 1000UL;

static void rememberRecentTx(const String &tnc2) {
  recentTxTnc2[recentTxNext] = tnc2;
  recentTxAt[recentTxNext] = millis();
  recentTxNext = (recentTxNext + 1) % 4;
}

static void consumeKissByte(uint8_t byte);
static void consumeGpsByte(char byte);
static bool sendTrackerStatus();
static bool sendTrackerPosition();
static void updateDisplay();

static bool equalsIgnoreCase(const char *left, const char *right) {
  while (*left && *right) {
    if (tolower(static_cast<unsigned char>(*left)) !=
        tolower(static_cast<unsigned char>(*right))) return false;
    ++left;
    ++right;
  }
  return *left == '\0' && *right == '\0';
}

static bool startsWithIgnoreCase(const char *text, const char *prefix) {
  while (*prefix) {
    if (!*text || tolower(static_cast<unsigned char>(*text)) !=
                  tolower(static_cast<unsigned char>(*prefix))) return false;
    ++text;
    ++prefix;
  }
  return true;
}

static bool validTrackerCallsign(const String &value) {
  const int dash = value.indexOf('-');
  const size_t baseLength = dash < 0 ? value.length() : static_cast<size_t>(dash);
  if (baseLength == 0 || baseLength > 6) return false;
  for (size_t i = 0; i < baseLength; ++i) {
    const unsigned char c = static_cast<unsigned char>(value[i]);
    if (!isalnum(c)) return false;
  }
  if (dash < 0) return true;
  if (value.indexOf('-', dash + 1) >= 0 || dash + 1 >= static_cast<int>(value.length()) ||
      value.length() > static_cast<size_t>(dash + 3)) return false;
  int ssid = 0;
  for (size_t i = static_cast<size_t>(dash + 1); i < value.length(); ++i) {
    if (!isdigit(static_cast<unsigned char>(value[i]))) return false;
    ssid = ssid * 10 + value[i] - '0';
  }
  return ssid <= 15;
}

static bool validTrackerText(const String &value, size_t maxLength) {
  if (value.length() > maxLength) return false;
  for (size_t i = 0; i < value.length(); ++i) {
    const unsigned char c = static_cast<unsigned char>(value[i]);
    if (c < 32 || c > 126) return false;
  }
  return true;
}

static bool saveTrackerSettings() {
  Preferences prefs;
  if (!prefs.begin("loratracker", false)) return false;
  const bool saved = prefs.putString("call", trackerCall) > 0 &&
                     prefs.putString("beacon", trackerBeaconText) > 0 &&
                     prefs.putString("status", trackerStatusText) > 0 &&
                     prefs.putBool("enabled", trackerEnabled);
  prefs.end();
  return saved;
}

static bool loadTrackerSettings() {
  Preferences prefs;
  if (!prefs.begin("loratracker", true)) {
    DBG_PRINT("Tracker settings unavailable; using defaults\n");
    return false;
  }
  String storedCall = prefs.getString("call", TRACKER_CALL_DEFAULT);
  String storedBeacon = prefs.getString("beacon", TRACKER_BEACON_TEXT_DEFAULT);
  String storedStatus = prefs.getString("status", TRACKER_STATUS_TEXT_DEFAULT);
  const bool enabled = prefs.getBool("enabled", false);
  prefs.end();

  storedCall.trim();
  storedCall.toUpperCase();
  trackerCall = validTrackerCallsign(storedCall) ? storedCall : TRACKER_CALL_DEFAULT;
  trackerBeaconText = validTrackerText(storedBeacon, 128) ? storedBeacon : TRACKER_BEACON_TEXT_DEFAULT;
  trackerStatusText = validTrackerText(storedStatus, 62) ? storedStatus : TRACKER_STATUS_TEXT_DEFAULT;
  DBG_PRINTF("Loaded tracker config: call=%s, beacon='%s', status='%s', enabled=%s\n",
             trackerCall.c_str(), trackerBeaconText.c_str(), trackerStatusText.c_str(),
             enabled ? "ON" : "OFF");
  return enabled;
}

static void setTrackerTextCommand(const char *settingName, const char *value,
                                  String &target, size_t maxLength) {
  String newValue(value);
  newValue.trim();
  if (!validTrackerText(newValue, maxLength)) {
    Serial.printf("%s rejected: use printable ASCII, max %u characters\n",
                  settingName, static_cast<unsigned>(maxLength));
    return;
  }
  const String previous = target;
  target = newValue;
  if (saveTrackerSettings()) {
    Serial.printf("%s saved to nonvolatile memory: %s\n", settingName, target.c_str());
    updateDisplay();
  } else {
    target = previous;
    Serial.printf("%s was not saved; previous value restored\n", settingName);
  }
}

static void setTrackerCallCommand(const char *value) {
  String newValue(value);
  newValue.trim();
  newValue.toUpperCase();
  if (!validTrackerCallsign(newValue)) {
    Serial.println(F("Call rejected: use CALL or CALL-SSID (base max 6, SSID 0-15)"));
    return;
  }
  const String previous = trackerCall;
  trackerCall = newValue;
  if (saveTrackerSettings()) {
    Serial.printf("Call saved to nonvolatile memory: %s\n", trackerCall.c_str());
    updateDisplay();
  } else {
    trackerCall = previous;
    Serial.println(F("Call was not saved; previous value restored"));
  }
}

static void executeSerialCommand() {
  serialCommand[serialCommandLength] = '\0';
  size_t start = 0;
  while (serialCommand[start] == ' ' || serialCommand[start] == '\t') ++start;
  size_t end = strlen(serialCommand);
  while (end > start && (serialCommand[end - 1] == ' ' || serialCommand[end - 1] == '\t'))
    serialCommand[--end] = '\0';
  const char *command = serialCommand + start;
  if (startsWithIgnoreCase(command, "Call=")) {
    setTrackerCallCommand(command + 5);
  } else if (startsWithIgnoreCase(command, "Beacontext=")) {
    setTrackerTextCommand("Beacontext", command + 11, trackerBeaconText, 128);
  } else if (startsWithIgnoreCase(command, "Statustext=")) {
    setTrackerTextCommand("Statustext", command + 11, trackerStatusText, 62);
  } else if (equalsIgnoreCase(command, "gps")) {
    const uint32_t ageMs = lastGpsFixAt ? millis() - lastGpsFixAt : 0;
    const bool currentFix = gpsFix && ageMs <= 5000;
    Serial.println(F("--- GPS status ---"));
    Serial.printf("UART1: RX GPIO%d, TX GPIO%d, %lu baud\n",
                  PIN_GPS_RX, PIN_GPS_TX, static_cast<unsigned long>(GPS_BAUD));
    Serial.printf("Bytes received: %lu; NMEA lines: %lu; RMC sentences: %lu\n",
                  static_cast<unsigned long>(gpsBytesReceived),
                  static_cast<unsigned long>(gpsLinesReceived),
                  static_cast<unsigned long>(gpsRmcCount));
    if (currentFix) Serial.println(F("Fix: valid"));
    else if (gpsRmcStatus == 'V') Serial.println(F("Fix: GPS reports no fix (RMC V)"));
    else if (gpsRmcStatus == '!') Serial.println(F("Fix: latest RMC checksum invalid"));
    else if (gpsRmcStatus == '?') Serial.println(F("Fix: no RMC sentence received"));
    else Serial.println(F("Fix: no current fix"));
    if (gpsLastRmcAt)
      Serial.printf("Last RMC sentence: %lu ms ago\n",
                    static_cast<unsigned long>(millis() - gpsLastRmcAt));
    if (lastGpsFixAt) {
      Serial.printf("Last position: %.5f, %.5f\n", gpsLatitude, gpsLongitude);
      Serial.printf("Last UTC: %s\n", gpsUtc);
      Serial.printf("Last valid RMC: %lu ms ago\n", static_cast<unsigned long>(ageMs));
    }
    Serial.println(F("------------------"));
  } else if (equalsIgnoreCase(command, "gpsraw")) {
    if (lastGpsNmeaLine[0]) Serial.printf("Last GPS NMEA: %s\n", lastGpsNmeaLine);
    else Serial.println(F("No complete GPS NMEA sentence received yet"));
  } else if (equalsIgnoreCase(command, "status")) {
    Serial.println(F("Manual tracker status TX requested"));
    const bool sent = sendTrackerStatus();
    Serial.printf("Manual tracker status TX result: %s\n", sent ? "sent" : "FAILED");
  } else if (equalsIgnoreCase(command, "beacon")) {
    if (!radioReady) {
      Serial.println(F("Manual beacon failed: LoRa radio is not ready"));
    } else if (!gpsFix || millis() - lastGpsFixAt > 5000) {
      Serial.println(F("Manual beacon failed: no current GPS fix"));
    } else {
      Serial.println(F("Manual position beacon TX requested"));
      const bool sent = sendTrackerPosition();
      Serial.printf("Manual position beacon TX result: %s\n", sent ? "sent" : "FAILED");
      updateDisplay();
    }
  } else if (end > start) {
    Serial.printf("Unknown command: %s\n", command);
    Serial.println(F("Commands: gps, gpsraw, status, beacon, Call=..., Beacontext=..., Statustext=..."));
  }
  serialCommandLength = 0;
}

static void handleSerialCommands() {
  while (Serial.available()) {
    const char byte = static_cast<char>(Serial.read());
    if (byte == '\r') continue;
    if (byte == '\n') {
      executeSerialCommand();
    } else if (serialCommandLength + 1 < sizeof(serialCommand)) {
      serialCommand[serialCommandLength++] = byte;
    } else {
      serialCommandLength = 0;
      Serial.println(F("Command too long"));
    }
  }
}

static double nmeaCoordinate(const char *value, char hemisphere) {
  if (!value || !*value) return 0.0;
  const double raw = atof(value);
  const int degrees = static_cast<int>(raw / 100.0);
  double decimal = degrees + (raw - degrees * 100.0) / 60.0;
  if (hemisphere == 'S' || hemisphere == 'W') decimal = -decimal;
  return decimal;
}

static void parseGpsRmc(char *line) {
  if (line[0] != '$') return;
  const size_t sentenceLength = strlen(line);
  const bool isRmc = sentenceLength >= 6 &&
                     (memcmp(line + sentenceLength - 3, "RMC", 3) == 0 ||
                      (sentenceLength >= 7 && memcmp(line + 3, "RMC", 3) == 0));
  if (!isRmc) return;
  ++gpsRmcCount;
  gpsLastRmcAt = millis();
  gpsRmcStatus = '!';
  char *star = strchr(line, '*');
  if (!star || strlen(star + 1) < 2) return;
  uint8_t checksum = 0;
  for (char *p = line + 1; p < star; ++p) checksum ^= static_cast<uint8_t>(*p);
  char expected[3] = {star[1], star[2], '\0'};
  if (checksum != static_cast<uint8_t>(strtoul(expected, nullptr, 16))) return;
  *star = '\0';

  char *fields[12] = {};
  size_t count = 0;
  char *save = nullptr;
  for (char *field = strtok_r(line, ",", &save); field && count < 12;
       field = strtok_r(nullptr, ",", &save)) fields[count++] = field;
  if (count < 7 || strlen(fields[0]) < 6 ||
      (strcmp(fields[0] + strlen(fields[0]) - 3, "RMC") != 0)) return;

  gpsRmcStatus = fields[2][0];
  if (gpsRmcStatus != 'A' || !fields[3][0] || !fields[4][0] ||
      !fields[5][0] || !fields[6][0]) {
    gpsFix = false;
    return;
  }
  gpsLatitude = nmeaCoordinate(fields[3], fields[4][0]);
  gpsLongitude = nmeaCoordinate(fields[5], fields[6][0]);
  gpsSpeedKmh = (count > 7 && fields[7][0]) ? atof(fields[7]) * 1.852 : 0.0;
  if (count > 8 && fields[8][0]) gpsCourseDegrees = atof(fields[8]);
  if (strlen(fields[1]) >= 6) {
    snprintf(gpsUtc, sizeof(gpsUtc), "%.2s:%.2s:%.2s",
             fields[1], fields[1] + 2, fields[1] + 4);
  }
  lastGpsFixAt = millis();
  gpsFix = true;
}

static void parseGpsGga(char *line) {
  if (line[0] != '$' || strlen(line) < 7 || memcmp(line + 3, "GGA", 3) != 0) return;
  char *star = strchr(line, '*');
  if (!star || strlen(star + 1) < 2) return;
  uint8_t checksum = 0;
  for (char *p = line + 1; p < star; ++p) checksum ^= static_cast<uint8_t>(*p);
  char expected[3] = {star[1], star[2], '\0'};
  if (checksum != static_cast<uint8_t>(strtoul(expected, nullptr, 16))) return;
  *star = '\0';

  char *fields[12] = {};
  size_t count = 0;
  char *save = nullptr;
  for (char *field = strtok_r(line, ",", &save); field && count < 12;
       field = strtok_r(nullptr, ",", &save)) fields[count++] = field;
  if (count < 8 || strlen(fields[0]) < 6 ||
      strcmp(fields[0] + strlen(fields[0]) - 3, "GGA") != 0) return;
  const int countInUse = atoi(fields[7]);
  if (countInUse < 0 || countInUse > 99) return;
  gpsSatellites = static_cast<uint8_t>(countInUse);
  lastGpsSatelliteAt = millis();
}

static void consumeGpsByte(char byte) {
  if (byte == '\r') return;
  if (byte == '\n') {
    gpsNmeaLine[gpsNmeaLength] = '\0';
    if (gpsNmeaLength) {
      ++gpsLinesReceived;
      strlcpy(lastGpsNmeaLine, gpsNmeaLine, sizeof(lastGpsNmeaLine));
    }
    parseGpsRmc(gpsNmeaLine);
    parseGpsGga(gpsNmeaLine);
    gpsNmeaLength = 0;
    return;
  }
  ++gpsBytesReceived;
  if (gpsNmeaLength + 1 < sizeof(gpsNmeaLine)) gpsNmeaLine[gpsNmeaLength++] = byte;
  else gpsNmeaLength = 0;
}

static uint32_t deriveBlePasskey(const BTAddress &address) {
  // Deterministic 6-digit FNV-1a hash of the stable public BLE MAC.
  // This is an identifier-based PIN, not a cryptographic secret.
  const uint8_t *mac = address.data(); // fixed LSB-first byte order from BTAddress
  uint32_t hash = 2166136261UL;
  for (size_t i = 0; i < 6; ++i) {
    hash ^= mac[i];
    hash *= 16777619UL;
  }
  hash ^= 0xB1E5A73DUL;
  hash *= 16777619UL;
  const uint32_t pin = hash % 1000000UL;
  return pin == 0 ? 1 : pin;
}

static uint16_t readBatteryAdcMillivolts() {
  // V3.1 enables the divider LOW; V3.2 changed it to HIGH. Read both
  // polarities and use the one that produces a plausible Li-ion voltage.
  uint32_t sampleLow = 0;
  uint32_t sampleHigh = 0;
  digitalWrite(PIN_BATTERY_ADC_CTRL, LOW);
  delay(5);
  for (int i = 0; i < 8; ++i) { sampleLow += analogReadMilliVolts(PIN_BATTERY_ADC); delay(2); }
  digitalWrite(PIN_BATTERY_ADC_CTRL, HIGH);
  delay(5);
  for (int i = 0; i < 8; ++i) { sampleHigh += analogReadMilliVolts(PIN_BATTERY_ADC); delay(2); }
  sampleLow /= 8;
  sampleHigh /= 8;
  const float vLow = (sampleLow / 1000.0f) * 4.9f;
  const float vHigh = (sampleHigh / 1000.0f) * 4.9f;
  const bool lowValid = vLow >= 2.5f && vLow <= 4.5f;
  const bool highValid = vHigh >= 2.5f && vHigh <= 4.5f;
  if (lowValid && !highValid) {
    batteryVoltage = vLow;
    batterySenseActiveHigh = false;
    digitalWrite(PIN_BATTERY_ADC_CTRL, HIGH); // LOW is active on V3/V3.1
    return sampleLow;
  }
  if (highValid && !lowValid) {
    batteryVoltage = vHigh;
    batterySenseActiveHigh = true;
    digitalWrite(PIN_BATTERY_ADC_CTRL, LOW); // HIGH is active on V3.2
    return sampleHigh;
  }
  if (lowValid && highValid) {
    batteryVoltage = (fabsf(vLow - 3.8f) < fabsf(vHigh - 3.8f)) ? vLow : vHigh;
    batterySenseActiveHigh = batteryVoltage == vHigh;
    digitalWrite(PIN_BATTERY_ADC_CTRL, (batteryVoltage == vLow) ? HIGH : LOW);
    return (batteryVoltage == vLow) ? sampleLow : sampleHigh;
  }
  digitalWrite(PIN_BATTERY_ADC_CTRL, LOW);
  batteryVoltage = 0.0f;
  return 0;
}

static uint8_t estimateBatteryPercent(float volts) {
  // Approximate Li-ion state-of-charge curve. The user requested 100% above 4.0 V.
  static const float voltagePoints[] = {3.30f, 3.50f, 3.60f, 3.70f, 3.75f, 3.80f,
                                        3.85f, 3.90f, 3.95f, 4.00f};
  static const uint8_t percentPoints[] = {0, 5, 10, 25, 40, 55, 70, 80, 87, 92};
  if (volts > 4.00f) return 100;
  if (volts <= voltagePoints[0]) return 0;
  for (size_t i = 1; i < sizeof(voltagePoints) / sizeof(voltagePoints[0]); ++i) {
    if (volts <= voltagePoints[i]) {
      const float portion = (volts - voltagePoints[i - 1]) /
                            (voltagePoints[i] - voltagePoints[i - 1]);
      return static_cast<uint8_t>(percentPoints[i - 1] +
             portion * (percentPoints[i] - percentPoints[i - 1]) + 0.5f);
    }
  }
  return 100;
}

static void updateBatteryReading() {
  const uint16_t adcMillivolts = readBatteryAdcMillivolts();
  batteryDetected = batteryVoltage >= 2.5f && batteryVoltage <= 4.5f;
  if (batteryDetected) batteryPercent = estimateBatteryPercent(batteryVoltage);
  else batteryPercent = 0;
  lastBatteryRead = millis();
  if (millis() - lastBatteryLog >= 60000UL) {
    DBG_PRINTF("Battery ADC: %u mV, battery %.3f V, %u%% (%s)\n",
               adcMillivolts, batteryVoltage, batteryPercent,
               batteryDetected ? "detected" : "not detected");
    lastBatteryLog = millis();
  }
}

static void updateDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  if (displayPage == 1) {
    display.println(F("LoRa APRS BLE-KISS"));
    display.println(bleConnected ? F("BLE: connected") : F("BLE: advertising"));
    display.print(F("BLE PIN: "));
    if (blePairingPin == 0) display.println(F("------"));
    else {
      char pinText[7];
      snprintf(pinText, sizeof(pinText), "%06lu", static_cast<unsigned long>(blePairingPin));
      display.println(pinText);
    }
    display.print(LORA_FREQUENCY_MHZ, 3);
    display.println(F(" MHz  SF12/BW125"));
    display.println(F("CR 4/5  CRC ON"));
    display.print(F("TNC: "));
    display.println(statusLine);
  } else if (displayPage == 2) {
    display.println(F("Battery status"));
    display.println();
    if (batteryDetected) {
      display.print(F("Voltage: "));
      display.print(batteryVoltage, 2);
      display.println(F(" V"));
      display.print(F("Charge:  "));
      display.print(batteryPercent);
      display.println(F(" %"));
      display.drawRect(0, 47, 122, 12, SSD1306_WHITE);
      display.fillRect(2, 49, (batteryPercent * 118) / 100, 8, SSD1306_WHITE);
    } else {
      display.println(F("Battery not detected"));
      display.println(F("Check battery input"));
    }
    display.println();
    display.println(F("PRG: next page"));
  } else if (displayPage == 3) {
    display.println(F("GPS position / UTC"));
    if (gpsFix && millis() - lastGpsFixAt <= 5000) {
      display.print(F("Lat: "));
      display.println(gpsLatitude, 5);
      display.print(F("Lon: "));
      display.println(gpsLongitude, 5);
      display.print(F("Speed: "));
      display.print(gpsSpeedKmh, 1);
      display.println(F(" km/h"));
      display.print(F("UTC: "));
      display.println(gpsUtc);
    } else {
      display.println(F("Waiting for GPS fix"));
      display.println(F("Speed: -- km/h"));
      display.print(F("UTC: "));
      display.println(gpsUtc);
    }
    display.print(F("Satellites: "));
    if (lastGpsSatelliteAt && millis() - lastGpsSatelliteAt <= 5000)
      display.println(gpsSatellites);
    else
      display.println(F("--"));
    display.println(F("PRG: next page"));
  } else if (displayPage == 4) {
    display.print(F("Tracker "));
    display.print(trackerEnabled ? F("ON") : F("OFF"));
    display.println(F(" | PRG 5s"));
    display.print(trackerCall);
    display.println(F(" Person /["));
    display.println(F("Slow15m Fast60s"));
    display.println(F("Low15 High60 km/h"));
    display.println(F("Turn66 Slp255 T20s"));
    String beaconPreview = trackerBeaconText;
    if (beaconPreview.length() > 15) beaconPreview = beaconPreview.substring(0, 12) + "...";
    display.print(F("Beacon: "));
    display.println(beaconPreview);
    display.println(F("Status: start + /10"));
    String statusPreview = trackerStatusText;
    if (statusPreview.length() > 21) statusPreview = statusPreview.substring(0, 18) + "...";
    display.println(statusPreview);
  } else {
    display.println(F("Shutdown"));
    display.println();
    if (shutdownPending) {
      display.println(F("Release PRG to sleep"));
      display.println(F("RST to restart"));
    } else {
      display.println(F("Press long for"));
      display.println(F("shutdown"));
      display.println();
      display.println(F("Hold PRG for 5 sec"));
    }
  }
  display.display();
}

static bool transmitTrackerLine(const char *tnc2) {
  if (!radioReady || !tnc2) return false;
  const size_t textLength = strlen(tnc2);
  if (textLength + 3 > MAX_RADIO_PACKET) return false;
  uint8_t airPacket[MAX_RADIO_PACKET];
  airPacket[0] = 0x3C;
  airPacket[1] = 0xFF;
  airPacket[2] = 0x01;
  memcpy(airPacket + 3, tnc2, textLength);

  DBG_PRINTF("LoRa Tracker TX TNC2: %s\n", tnc2);
  radioPacketPending = false;
  radioTxActive = true;
  const int16_t result = radio.transmit(airPacket, textLength + 3);
  if (result == RADIOLIB_ERR_NONE) {
    rememberRecentTx(String(tnc2));
    strlcpy(statusLine, "Tracker TX sent", sizeof(statusLine));
  } else {
    strlcpy(statusLine, "Tracker TX error", sizeof(statusLine));
    DBG_PRINTF("LoRa Tracker TX error: %d\n", result);
  }
  radio.startReceive();
  radioPacketPending = false;
  radioTxActive = false;
  return result == RADIOLIB_ERR_NONE;
}

static uint32_t smartBeaconIntervalMs() {
  if (gpsSpeedKmh <= TRACKER_LOW_SPEED_KMH) return TRACKER_SLOW_RATE_MS;
  if (gpsSpeedKmh >= TRACKER_HIGH_SPEED_KMH) return TRACKER_FAST_RATE_MS;
  static constexpr float speedPointsKmh[] = {15.0f, 20.0f, 30.0f, 45.0f, 60.0f};
  static constexpr uint16_t intervalPointsSeconds[] = {900, 180, 120, 80, 60};
  for (size_t i = 1; i < sizeof(speedPointsKmh) / sizeof(speedPointsKmh[0]); ++i) {
    if (gpsSpeedKmh <= speedPointsKmh[i]) {
      const float portion = (gpsSpeedKmh - speedPointsKmh[i - 1]) /
                            (speedPointsKmh[i] - speedPointsKmh[i - 1]);
      const float seconds = intervalPointsSeconds[i - 1] + portion *
          (intervalPointsSeconds[i] - intervalPointsSeconds[i - 1]);
      return static_cast<uint32_t>(seconds * 1000.0f + 0.5f);
    }
  }
  return TRACKER_FAST_RATE_MS;
}

static String expandBatteryPlaceholders(const String &text) {
  String expanded = text;
  char voltageText[16];
  char percentText[8];
  if (batteryDetected) {
    snprintf(voltageText, sizeof(voltageText), "%.3fV", batteryVoltage);
    snprintf(percentText, sizeof(percentText), "%03u%%",
             static_cast<unsigned>(batteryPercent));
  } else {
    strlcpy(voltageText, "N/A", sizeof(voltageText));
    strlcpy(percentText, "N/A", sizeof(percentText));
  }
  expanded.replace("$volt", voltageText);
  expanded.replace("$prozent", percentText);
  return expanded;
}

static bool sendTrackerStatus() {
  updateBatteryReading();
  const String expandedStatus = expandBatteryPlaceholders(trackerStatusText);
  char statusTnc2[220];
  snprintf(statusTnc2, sizeof(statusTnc2), "%s>%s:>%s", trackerCall.c_str(),
           TRACKER_DEST_PATH, expandedStatus.c_str());
  DBG_PRINTF("Tracker status packet: %s\n", statusTnc2);
  if (!radioReady) {
    DBG_PRINT("Tracker status TX blocked: LoRa radio is not ready\n");
    return false;
  }
  return transmitTrackerLine(statusTnc2);
}

static double headingDifference(double first, double second) {
  double difference = fabs(first - second);
  return difference > 180.0 ? 360.0 - difference : difference;
}

static bool sendTrackerPosition() {
  trackerHasAttempted = true;
  trackerLastAttemptAt = millis();
  updateBatteryReading();
  double latitude = fabs(gpsLatitude);
  double longitude = fabs(gpsLongitude);
  int latitudeDegrees = static_cast<int>(latitude);
  int longitudeDegrees = static_cast<int>(longitude);
  double latitudeMinutes = (latitude - latitudeDegrees) * 60.0;
  double longitudeMinutes = (longitude - longitudeDegrees) * 60.0;
  if (latitudeMinutes >= 59.995) { ++latitudeDegrees; latitudeMinutes = 0.0; }
  if (longitudeMinutes >= 59.995) { ++longitudeDegrees; longitudeMinutes = 0.0; }

  char latitudeText[10];
  char longitudeText[11];
  snprintf(latitudeText, sizeof(latitudeText), "%02d%05.2f%c", latitudeDegrees,
           latitudeMinutes, gpsLatitude < 0.0 ? 'S' : 'N');
  snprintf(longitudeText, sizeof(longitudeText), "%03d%05.2f%c", longitudeDegrees,
           longitudeMinutes, gpsLongitude < 0.0 ? 'W' : 'E');
  const String expandedComment = expandBatteryPlaceholders(trackerBeaconText);
  char tnc2[MAX_RADIO_PACKET];
  // Deliberately omit course/speed and altitude fields from the position report.
  snprintf(tnc2, sizeof(tnc2), "%s>%s:=%s/%s[%s", trackerCall.c_str(),
           TRACKER_DEST_PATH, latitudeText, longitudeText, expandedComment.c_str());
  if (!transmitTrackerLine(tnc2)) return false;

  ++trackerPositionBeaconCount;
  trackerLastBeaconAt = millis();
  trackerLastBeaconCourse = gpsCourseDegrees;
  trackerHasBeaconed = true;
  if (trackerPositionBeaconCount % 10 == 0) {
    sendTrackerStatus();
  }
  return true;
}

static String callsignWithoutSsid(String callsign) {
  callsign.trim();
  callsign.toUpperCase();
  const int dash = callsign.indexOf('-');
  if (dash >= 0) callsign.remove(dash);
  return callsign;
}

static bool sendAprsMessage(const String &recipient, const String &messageText) {
  if (!radioReady || recipient.length() == 0) return false;
  char recipientField[10];
  snprintf(recipientField, sizeof(recipientField), "%-9.9s", recipient.c_str());
  char tnc2[MAX_RADIO_PACKET];
  const int written = snprintf(tnc2, sizeof(tnc2), "%s>%s::%s:%s",
                               trackerCall.c_str(), TRACKER_DEST_PATH,
                               recipientField, messageText.c_str());
  if (written <= 0 || static_cast<size_t>(written) >= sizeof(tnc2)) {
    DBG_PRINT("APRS message TX rejected: packet too long\n");
    return false;
  }
  DBG_PRINTF("APRS message TX: %s\n", tnc2);
  return transmitTrackerLine(tnc2);
}

static void handleIncomingAprsMessage(const String &tnc2) {
  const int headerEnd = tnc2.indexOf(':');
  const int sourceEnd = tnc2.indexOf('>');
  if (sourceEnd <= 0 || headerEnd <= sourceEnd) {
    DBG_PRINTF("APRS message parser: invalid TNC2 header (sourceEnd=%d, infoStart=%d)\n",
               sourceEnd, headerEnd);
    return;
  }

  String source = tnc2.substring(0, sourceEnd);
  source.trim();
  source.toUpperCase();
  const String ownCallBase = callsignWithoutSsid(trackerCall);
  if (!validTrackerCallsign(source)) {
    DBG_PRINTF("APRS message ignored: invalid source callsign '%s'\n", source.c_str());
    return;
  }
  String configuredTrackerCall = trackerCall;
  configuredTrackerCall.trim();
  configuredTrackerCall.toUpperCase();
  if (source == configuredTrackerCall) {
    DBG_PRINTF("APRS message ignored: source %s is this tracker\n", source.c_str());
    return;
  }
  if (callsignWithoutSsid(source) != ownCallBase) {
    DBG_PRINTF("APRS message ignored: sender %s is not local callsign %s (SSID ignored)\n",
               source.c_str(), trackerCall.c_str());
    return;
  }

  const String information = tnc2.substring(headerEnd + 1);
  if (information.length() < 12 || information[0] != ':') {
    DBG_PRINTF("APRS message ignored: invalid message information field '%s'\n",
               information.c_str());
    return;
  }
  const int recipientEnd = information.indexOf(':', 1);
  if (recipientEnd < 0) {
    DBG_PRINTF("APRS message ignored: recipient separator missing in '%s'\n",
               information.c_str());
    return;
  }
  String recipient = information.substring(1, recipientEnd);
  recipient.trim();
  recipient.toUpperCase();
  if (!validTrackerCallsign(recipient)) {
    DBG_PRINTF("APRS message ignored: invalid recipient callsign '%s'\n", recipient.c_str());
    return;
  }
  if (callsignWithoutSsid(recipient) != ownCallBase) {
    DBG_PRINTF("APRS message ignored: recipient %s does not match local call %s (SSID ignored)\n",
               recipient.c_str(), trackerCall.c_str());
    return;
  }

  String messageText = information.substring(recipientEnd + 1);
  String messageId;
  const int idStart = messageText.lastIndexOf('{');
  if (idStart >= 0 && idStart + 1 < static_cast<int>(messageText.length())) {
    const String candidate = messageText.substring(idStart + 1);
    bool validId = candidate.length() <= 5;
    for (size_t i = 0; i < candidate.length(); ++i)
      if (!isalnum(static_cast<unsigned char>(candidate[i]))) validId = false;
    if (validId) {
      messageId = candidate;
      messageText = messageText.substring(0, idStart);
    }
  }
  messageText.trim();
  String lowerMessage = messageText;
  lowerMessage.toLowerCase();
  if (lowerMessage.startsWith("ack") || lowerMessage.startsWith("rej")) return;

  DBG_PRINTF("APRS message for %s from %s: %s\n",
             trackerCall.c_str(), source.c_str(), messageText.c_str());
  if (messageId.length()) {
    const bool ackSent = sendAprsMessage(source, String("ack") + messageId);
    DBG_PRINTF("APRS ACK to %s (ack%s): %s\n", source.c_str(), messageId.c_str(),
               ackSent ? "sent" : "FAILED");
  } else {
    DBG_PRINT("APRS message has no message ID; standards-based ACK cannot be sent\n");
  }

  const bool currentFix = gpsFix && millis() - lastGpsFixAt <= 5000;
  char reply[144];
  if (messageText.equalsIgnoreCase("Position")) {
    if (currentFix) {
      snprintf(reply, sizeof(reply), "Pos %.5f,%.5f Kurs %.0fdeg Speed %.1fkm/h",
               gpsLatitude, gpsLongitude, gpsCourseDegrees, gpsSpeedKmh);
    } else {
      strlcpy(reply, "GPS-Fix nicht verfuegbar", sizeof(reply));
    }
    const bool replySent = sendAprsMessage(source, reply);
    DBG_PRINTF("APRS Position reply to %s: %s\n", source.c_str(),
               replySent ? "sent" : "FAILED");
  } else if (messageText.equalsIgnoreCase("Status")) {
    updateBatteryReading();
    if (currentFix && batteryDetected) {
      snprintf(reply, sizeof(reply), "Pos %.5f,%.5f Akku %.3fV %03u%%",
               gpsLatitude, gpsLongitude, batteryVoltage,
               static_cast<unsigned>(batteryPercent));
    } else if (currentFix) {
      snprintf(reply, sizeof(reply), "Pos %.5f,%.5f Akku N/A",
               gpsLatitude, gpsLongitude);
    } else if (batteryDetected) {
      snprintf(reply, sizeof(reply), "GPS-Fix fehlt Akku %.3fV %03u%%",
               batteryVoltage, static_cast<unsigned>(batteryPercent));
    } else {
      strlcpy(reply, "GPS-Fix und Akku nicht verfuegbar", sizeof(reply));
    }
    const bool replySent = sendAprsMessage(source, reply);
    DBG_PRINTF("APRS Status reply to %s: %s\n", source.c_str(),
               replySent ? "sent" : "FAILED");
  } else {
    DBG_PRINTF("APRS message from %s acknowledged; no automatic reply for text '%s'\n",
               source.c_str(), messageText.c_str());
  }
}

static void handleSmartBeaconing() {
  if (!trackerEnabled || !radioReady || radioPacketPending || !gpsFix ||
      millis() - lastGpsFixAt > 5000) return;
  if (trackerHasAttempted && millis() - trackerLastAttemptAt < TRACKER_RETRY_MS) return;
  if (!trackerHasBeaconed) {
    sendTrackerPosition();
    return;
  }

  const uint32_t sinceLastBeacon = millis() - trackerLastBeaconAt;
  bool turnBeaconDue = false;
  if (gpsSpeedKmh > 1.0 && sinceLastBeacon >= TRACKER_TURN_TIME_MS) {
    const double threshold = TRACKER_TURN_ANGLE_DEG + TRACKER_TURN_SLOPE / gpsSpeedKmh;
    turnBeaconDue = headingDifference(gpsCourseDegrees, trackerLastBeaconCourse) >= threshold;
  }
  if (turnBeaconDue || sinceLastBeacon >= smartBeaconIntervalMs()) sendTrackerPosition();
}

static void toggleTracker() {
  trackerEnabled = !trackerEnabled;
  Preferences trackerPrefs;
  if (trackerPrefs.begin("loratracker", false)) {
    trackerPrefs.putBool("enabled", trackerEnabled);
    trackerPrefs.end();
  } else {
    DBG_PRINT("Tracker setting could not be saved to flash\n");
  }
  if (trackerEnabled) {
    trackerHasBeaconed = false;
    trackerHasAttempted = false;
  }
  strlcpy(statusLine, trackerEnabled ? "Tracker enabled" : "Tracker disabled",
          sizeof(statusLine));
  DBG_PRINTF("SmartBeaconing %s; station %s; status on enable and every 10 position beacons\n",
             trackerEnabled ? "enabled" : "disabled", trackerCall.c_str());
  if (trackerEnabled) sendTrackerStatus();
  updateDisplay();
}

static void enterDeepSleep() {
  shutdownPending = true;
  updateDisplay();
  DBG_PRINT("Shutdown confirmed: release PRG to enter deep sleep\n");
  // Do not sleep while GPIO0 is low, or the wake condition would fire at once.
  while (digitalRead(PIN_PRG) == LOW) delay(10);
  delay(80); // debounce the release

  radio.sleep();
  BLE.end(true);
  display.ssd1306_command(SSD1306_DISPLAYOFF);
  Wire.end();
  SPI.end();
  digitalWrite(PIN_BATTERY_ADC_CTRL, batterySenseActiveHigh ? LOW : HIGH);
  digitalWrite(PIN_VEXT, HIGH); // switch off OLED and external peripherals

  // Do not configure a GPIO/timer wake source: only reset or power cycling
  // should restart this device from deep sleep.
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  DBG_PRINT("Entering ESP32 deep sleep; reset or power-cycle to restart\n");
  Serial.flush();
  esp_deep_sleep_start();
  while (true) {}
}

static void sendKissFrame(const uint8_t *payload, size_t length) {
  if (!bleConnected || !bleTx) return;
  uint8_t out[2 * MAX_RADIO_PACKET + 4];
  size_t n = 0;
  out[n++] = KISS_FEND;
  out[n++] = 0x00; // port 0, data frame
  for (size_t i = 0; i < length && n + 2 < sizeof(out); ++i) {
    if (payload[i] == KISS_FEND) {
      out[n++] = KISS_FESC; out[n++] = KISS_TFEND;
    } else if (payload[i] == KISS_FESC) {
      out[n++] = KISS_FESC; out[n++] = KISS_TFESC;
    } else out[n++] = payload[i];
  }
  out[n++] = KISS_FEND;
  // BLE KISS is a byte stream; split frames to fit the default 23-byte MTU.
  for (size_t offset = 0; offset < n; ) {
    const size_t chunk = (n - offset > 20) ? 20 : (n - offset);
    bleTx.setValue(out + offset, chunk);
    bleTx.notify();
    offset += chunk;
    delay(4);
  }
}

// Convert a KISS AX.25 UI frame to LoRa-APRS TNC2 text.
static String decodeAx25Address(const uint8_t *address, bool isDigipeater) {
  String result;
  for (uint8_t i = 0; i < 6; ++i) {
    const char c = static_cast<char>(address[i] >> 1);
    if (c != ' ') result += c;
  }
  const uint8_t ssid = (address[6] >> 1) & 0x0F;
  if (ssid != 0) {
    result += '-';
    result += String(ssid);
  }
  // In AX.25 bit 7 is a repeater-used bit only for digipeater addresses.
  // On destination/source it is a command/response bit, never a TNC2 '*'.
  if (isDigipeater && (address[6] & 0x80)) result += '*';
  return result;
}

static bool kissAx25ToTnc2(const uint8_t *kissData, size_t kissDataLength,
                           String &tnc2) {
  if (kissDataLength < 1 + 14 + 2 || (kissData[0] & 0x0F) != 0) return false;
  size_t offset = 1; // KISS command byte
  String addresses[10];
  size_t addressCount = 0;
  bool lastAddress = false;
  while (!lastAddress && addressCount < 10 && offset + 7 <= kissDataLength) {
    const bool isDigipeater = addressCount >= 2;
    addresses[addressCount] = decodeAx25Address(kissData + offset, isDigipeater);
    ++addressCount;
    lastAddress = (kissData[offset + 6] & 0x01) != 0;
    offset += 7;
  }
  if (!lastAddress || addressCount < 2 || offset + 2 > kissDataLength) return false;
  // LoRa APRS carries APRS UI frames as TNC2. Other AX.25 frame types
  // cannot be represented in that format.
  if (kissData[offset] != 0x03 || kissData[offset + 1] != 0xF0) return false;

  tnc2 = addresses[1] + ">" + addresses[0];
  for (size_t i = 2; i < addressCount; ++i) tnc2 += "," + addresses[i];
  tnc2 += ":";
  for (size_t i = offset + 2; i < kissDataLength; ++i) tnc2 += static_cast<char>(kissData[i]);
  return true;
}

static bool appendAx25Address(uint8_t *out, size_t &length, const String &address,
                              bool lastAddress) {
  String value = address;
  bool repeated = value.endsWith("*");
  if (repeated) value.remove(value.length() - 1);
  int dash = value.lastIndexOf('-');
  int ssid = 0;
  if (dash >= 0) {
    if (dash == 0 || dash + 1 >= value.length()) return false;
    ssid = value.substring(dash + 1).toInt();
    if (ssid < 0 || ssid > 15) return false;
    value = value.substring(0, dash);
  }
  if (value.length() == 0 || value.length() > 6 || length + 7 > 300) return false;
  value.toUpperCase();
  for (size_t i = 0; i < 6; ++i) {
    const char c = i < value.length() ? value[i] : ' ';
    if (c < ' ' || c > '~') return false;
    out[length++] = static_cast<uint8_t>(c << 1);
  }
  out[length++] = static_cast<uint8_t>(0x60 | (ssid << 1) |
                                       (repeated ? 0x80 : 0) |
                                       (lastAddress ? 0x01 : 0));
  return true;
}

// Convert LoRa-APRS TNC2 text to a KISS AX.25 UI frame for the phone.
static bool tnc2ToAx25(const uint8_t *airData, size_t airLength,
                       uint8_t *ax25, size_t &ax25Length, String *decodedLine = nullptr) {
  static const uint8_t marker[] = {0x3C, 0xFF, 0x01};
  if (airLength < sizeof(marker) + 1 || memcmp(airData, marker, sizeof(marker)) != 0) return false;
  String line;
  for (size_t i = sizeof(marker); i < airLength; ++i) line += static_cast<char>(airData[i]);
  const int colon = line.indexOf(':');
  const int gt = line.indexOf('>');
  if (gt <= 0 || colon <= gt + 1) return false;
  if (decodedLine) *decodedLine = line;

  String source = line.substring(0, gt);
  String route = line.substring(gt + 1, colon);
  String path[8];
  size_t pathCount = 0;
  int cursor = 0;
  while (cursor < route.length() && pathCount < 8) {
    const int comma = route.indexOf(',', cursor);
    const int end = comma < 0 ? route.length() : comma;
    String part = route.substring(cursor, end);
    if (part.length() == 0) return false;
    path[pathCount++] = part;
    cursor = end + 1;
  }
  if (cursor < route.length() || route.length() == 0) return false;

  ax25Length = 0;
  ax25[ax25Length++] = 0x00; // KISS port 0, data frame
  if (!appendAx25Address(ax25, ax25Length, path[0], false)) return false; // destination
  if (!appendAx25Address(ax25, ax25Length, source, pathCount == 1)) return false;
  for (size_t i = 1; i < pathCount; ++i) {
    if (!appendAx25Address(ax25, ax25Length, path[i], i + 1 == pathCount)) return false;
  }
  ax25[ax25Length++] = 0x03; // UI control
  ax25[ax25Length++] = 0xF0; // no layer 3 protocol
  for (size_t i = colon + 1; i < line.length() && ax25Length < 299; ++i)
    ax25[ax25Length++] = static_cast<uint8_t>(line[i]);
  return true;
}

static void processKissFrame() {
  if (kissLength == 0) return;
  const uint8_t command = kissBuffer[0];
  const uint8_t type = command & 0x0F;
  DBG_PRINTF("KISS frame: command=0x%02X, payload=%u bytes\n",
             command, static_cast<unsigned>(kissLength - 1));
  if (type == 0x00 && kissLength > 1) { // KISS data frame
    String tnc2;
    if (!kissAx25ToTnc2(kissBuffer, kissLength, tnc2)) {
      strlcpy(statusLine, "AX.25 decode err", sizeof(statusLine));
      DBG_PRINT("KISS TX rejected: expected an AX.25 UI/APRS frame\n");
      updateDisplay();
      return;
    }
    uint8_t airPacket[300];
    airPacket[0] = 0x3C;
    airPacket[1] = 0xFF;
    airPacket[2] = 0x01;
    const size_t textLength = tnc2.length();
    if (textLength > 252) { // SX1262 max payload 255 bytes, including marker
      strlcpy(statusLine, "APRS packet long", sizeof(statusLine));
      updateDisplay();
      return;
    }
    memcpy(airPacket + 3, tnc2.c_str(), textLength);
    DBG_PRINTF("LoRa APRS TX TNC2: %s\n", tnc2.c_str());
    radioPacketPending = false;
    radioTxActive = true;
    int16_t result = radio.transmit(airPacket, textLength + 3);
    if (result == RADIOLIB_ERR_NONE) {
      rememberRecentTx(tnc2);
      strlcpy(statusLine, "TX sent", sizeof(statusLine));
      DBG_PRINT("LoRa TX complete\n");
    } else {
      strlcpy(statusLine, "TX error", sizeof(statusLine));
      Serial.printf("LoRa TX error: %d\n", result);
    }
    // Blocking transmit leaves the radio out of receive mode.
    radio.startReceive();
    radioPacketPending = false; // discard any TX-done IRQ seen on DIO1
    radioTxActive = false;
  } else if (type == 0x01) { // TXDELAY
    strlcpy(statusLine, "KISS TXDELAY", sizeof(statusLine));
  } else if (type == 0x02) { // Persistence
    strlcpy(statusLine, "KISS P", sizeof(statusLine));
  } else if (type == 0x03) { // Slot time
    strlcpy(statusLine, "KISS SLOT", sizeof(statusLine));
  } else if (type == 0x04) { // TX tail
    strlcpy(statusLine, "KISS TXTAIL", sizeof(statusLine));
  } else if (type == 0x05) { // Full duplex
    strlcpy(statusLine, "KISS duplex", sizeof(statusLine));
  }
  updateDisplay();
}

static void consumeKissByte(uint8_t byte) {
  if (byte == KISS_FEND) {
    if (kissInFrame) processKissFrame();
    kissInFrame = true;
    kissEscape = false;
    kissLength = 0;
    return;
  }
  if (!kissInFrame) return;
  if (kissEscape) {
    if (byte == KISS_TFEND) byte = KISS_FEND;
    else if (byte == KISS_TFESC) byte = KISS_FESC;
    kissEscape = false;
  } else if (byte == KISS_FESC) {
    kissEscape = true;
    return;
  }
  if (kissLength < sizeof(kissBuffer)) kissBuffer[kissLength++] = byte;
  else { kissLength = 0; kissInFrame = false; strlcpy(statusLine, "KISS overflow", sizeof(statusLine)); }
}

static void onRadioReceive() {
  if (!radioTxActive) radioPacketPending = true;
}

static void startBle() {
  DBG_PRINTF("BLE: initializing as '%s'\n", BLE_NAME);
  BTStatus bleStatus = BLE.begin(BLE_NAME);
  if (bleStatus != BTStatus::OK) {
    DBG_PRINTF("BLE: initialization failed, status=%d\n", static_cast<int>(bleStatus));
    strlcpy(statusLine, "BLE init failed", sizeof(statusLine));
    return;
  }
  DBG_PRINT("BLE: stack initialized\n");
  BTStatus addressTypeStatus = BLE.setOwnAddressType(BTAddress::Public);
  DBG_PRINTF("BLE: public address type status=%d\n", static_cast<int>(addressTypeStatus));
  const BTAddress bleAddress = BLE.getAddress();
  blePairingPin = deriveBlePasskey(bleAddress);
  const String bleAddressText = bleAddress.toString(true);
  DBG_PRINTF("BLE public address: %s\n", bleAddressText.c_str());

  // Clear any old Just-Works/passkey bonds once after this security change,
  // then preserve the new authenticated bond across reboots.
  BLESecurity security = BLE.getSecurity();
  Preferences bondPrefs;
  bondPrefs.begin("blekiss", false);
  const bool cleanupDone = bondPrefs.getBool("bondfix5", false);
  if (!cleanupDone) {
    const size_t oldBondCount = security.getBondedDevices().size();
    if (oldBondCount > 0) {
      const BTStatus clearStatus = security.deleteAllBonds();
      DBG_PRINTF("BLE: one-time cleanup removed %u old bond(s), status=%d\n",
                 static_cast<unsigned>(oldBondCount), static_cast<int>(clearStatus));
    } else {
      DBG_PRINT("BLE: one-time cleanup found no saved bonds\n");
    }
    bondPrefs.putBool("bondfix5", true);
  } else {
    DBG_PRINT("BLE: old-bond cleanup already completed\n");
  }
  bondPrefs.end();
  security.onAuthenticationComplete([](const BLEConnInfo &, bool success) {
    DBG_PRINTF("BLE pairing/authentication: %s\n", success ? "success" : "FAILED");
  });
  security.setIOCapability(BLEIOCapability::DisplayOnly);
  security.setAuthenticationMode(true, true, true); // bonding + MITM + LE Secure Connections
  security.setStaticPassKey(blePairingPin);
  DBG_PRINTF("BLE: passkey pairing enabled, PIN=%06lu\n",
             static_cast<unsigned long>(blePairingPin));

  bleServer = BLE.createServer();
  bleServer.advertiseOnDisconnect(true);
  bleServer.onConnect([](BLEServer &, const BLEConnInfo &) {
    bleConnected = true;
    strlcpy(statusLine, "BLE connected", sizeof(statusLine));
    DBG_PRINT("BLE: central connected\n");
  });
  bleServer.onDisconnect([](BLEServer &, const BLEConnInfo &, uint8_t reason) {
    bleConnected = false;
    strlcpy(statusLine, "BLE advertising", sizeof(statusLine));
    DBG_PRINTF("BLE: central disconnected, reason=0x%02X\n", reason);
  });

  BLEService service = bleServer.createService(KISS_SERVICE_UUID, 8);
  bleTx = service.createCharacteristic(KISS_RX_UUID, BLEProperty::Notify,
                                       BLEPermission::None);
  BLECharacteristic bleRx = service.createCharacteristic(
      KISS_TX_UUID, BLEProperty::Write | BLEProperty::WriteNR,
      BLEPermission::WriteAuthenticated);
  bleRx.onWrite([](BLECharacteristic &characteristic, const BLEConnInfo &) {
    size_t length = 0;
    const uint8_t *data = characteristic.getValue(&length);
    DBG_PRINTF("BLE KISS write: %u bytes\n", static_cast<unsigned>(length));
    for (size_t i = 0; data && i < length; ++i) consumeKissByte(data[i]);
  });

  bleStatus = bleServer.start();
  DBG_PRINTF("BLE: GATT server start status=%d\n", static_cast<int>(bleStatus));
  BLEAdvertising advertising = bleServer.getAdvertising();
  advertising.addServiceUUID(KISS_SERVICE_UUID);
  advertising.setName(BLE_NAME);
  bleStatus = advertising.start();
  DBG_PRINTF("BLE: advertising start status=%d; service UUID %s\n",
             static_cast<int>(bleStatus), "00000001-BA2A-46C9-AE49-01B0961F68BB");
}

static void printBootStatus() {
  Serial.println();
  Serial.println(F("========== BOOT STATUS =========="));
  Serial.printf("Firmware: LoRa APRS BLE-KISS %s\n", FIRMWARE_BUILD);
  Serial.printf("CPU: %u MHz | Serial: 115200 baud\n", getCpuFrequencyMhz());

  Serial.printf("LoRa radio: %s\n", radioReady ? "ready, RX listening" : "NOT READY");
  Serial.printf("LoRa: %.3f MHz | SF%u | BW %.0f kHz | CR 4/%u | CRC on | TX %d dBm\n",
                LORA_FREQUENCY_MHZ, LORA_SPREADING_FACTOR, LORA_BANDWIDTH_KHZ,
                LORA_CODING_RATE, LORA_TX_POWER_DBM);

  Serial.printf("BLE: %s | name: %s\n",
                blePairingPin ? (bleConnected ? "connected" : "advertising") : "unavailable",
                BLE_NAME);
  if (blePairingPin) {
    const BTAddress address = BLE.getAddress();
    const String addressText = address.toString(true);
    Serial.printf("BLE address: %s | passkey: %06lu\n", addressText.c_str(),
                  static_cast<unsigned long>(blePairingPin));
  }

  const bool currentGpsFix = gpsFix && millis() - lastGpsFixAt <= 5000;
  Serial.printf("GPS UART1: RX GPIO%d / TX GPIO%d | %lu baud | %s\n",
                PIN_GPS_RX, PIN_GPS_TX, static_cast<unsigned long>(GPS_BAUD),
                currentGpsFix ? "FIX VALID" : "waiting for fix");
  if (currentGpsFix) {
    Serial.printf("GPS position: %.5f, %.5f | UTC %s\n",
                  gpsLatitude, gpsLongitude, gpsUtc);
  }

  if (batteryDetected) {
    Serial.printf("Battery: %.2f V | %u%%\n", batteryVoltage, batteryPercent);
  } else {
    Serial.println(F("Battery: not detected"));
  }

  Serial.printf("Tracker: %s | call: %s | person symbol /[\n",
                trackerEnabled ? "ENABLED" : "disabled", trackerCall.c_str());
  Serial.printf("SmartBeaconing: slow %lu min, fast %lu s, low %.0f, high %.0f km/h\n",
                static_cast<unsigned long>(TRACKER_SLOW_RATE_MS / 60000UL),
                static_cast<unsigned long>(TRACKER_FAST_RATE_MS / 1000UL),
                TRACKER_LOW_SPEED_KMH, TRACKER_HIGH_SPEED_KMH);
  Serial.println(F("Rate points: 15 km/h=900 s, 20=180 s, 30=120 s, 45=80 s, 60=60 s"));
  Serial.printf("Turn: %.0f deg, slope %.0f, time %lu s | status on start and every 10 position beacons\n",
                TRACKER_TURN_ANGLE_DEG, TRACKER_TURN_SLOPE,
                static_cast<unsigned long>(TRACKER_TURN_TIME_MS / 1000UL));
  Serial.printf("Beacon comment: %s | Status text: %s\n",
                trackerBeaconText.c_str(), trackerStatusText.c_str());
  Serial.printf("Display page: %u | PRG short: next page | page 4 hold 5 s: tracker toggle | page 5 hold 5 s: shutdown\n",
                displayPage);
  Serial.println(F("Commands: gps, gpsraw, status, beacon, Call=..., Beacontext=..., Statustext=..."));
  Serial.println(F("Battery placeholders: $volt, $prozent"));
  Serial.println(F("================================="));
  Serial.flush();
  lastBatteryLog = millis(); // boot report already displayed the initial battery level
}

void setup() {
  setCpuFrequencyMhz(80);
  Serial.begin(115200);
  delay(200);
  trackerEnabled = loadTrackerSettings();
  DBG_PRINTF("\nLoRa APRS BLE-KISS TNC build %s\n", FIRMWARE_BUILD);
  DBG_PRINTF("CPU frequency: %u MHz\n", getCpuFrequencyMhz());
  DBG_PRINT("Serial commands: gps, gpsraw, status, beacon, Call=..., Beacontext=..., Statustext=...\n");
  DBG_PRINTF("Radio config: %.3f MHz, SF%u, BW %.0f kHz, CR 4/%u, CRC on\n",
             LORA_FREQUENCY_MHZ, LORA_SPREADING_FACTOR,
             LORA_BANDWIDTH_KHZ, LORA_CODING_RATE);

  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, LOW); // power OLED/peripherals
  pinMode(PIN_PRG, INPUT_PULLUP);
  pinMode(PIN_BATTERY_ADC_CTRL, OUTPUT);
  digitalWrite(PIN_BATTERY_ADC_CTRL, LOW);
  analogReadResolution(12);
  previousPrgState = digitalRead(PIN_PRG);
  pinMode(PIN_OLED_RST, OUTPUT);
  digitalWrite(PIN_OLED_RST, LOW); delay(20);
  digitalWrite(PIN_OLED_RST, HIGH); delay(20);
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  DBG_PRINTF("GPS UART1: RX GPIO%d, TX GPIO%d, %lu baud\n",
             PIN_GPS_RX, PIN_GPS_TX, static_cast<unsigned long>(GPS_BAUD));
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED init failed"));
  }
  updateBatteryReading();
  updateDisplay();

  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_CS);
  ConfigLoRa_t radioConfig;
  radioConfig.frequency = 433775000UL;
  radioConfig.bandwidth = 125000UL;
  radioConfig.spreadingFactor = LORA_SPREADING_FACTOR;
  radioConfig.codingRate = LORA_CODING_RATE;
  radioConfig.syncWord = RADIOLIB_SX126X_SYNC_WORD_PRIVATE;
  radioConfig.power = LORA_TX_POWER_DBM;
  radioConfig.preambleLength = 8;
  int16_t state = radio.begin(radioConfig);
  if (state != RADIOLIB_ERR_NONE) {
    DBG_PRINTF("SX1262 init failed: %d\n", state);
    strlcpy(statusLine, "Radio init failed", sizeof(statusLine));
  } else {
    radio.setDio2AsRfSwitch(true);
    radio.setCRC(2);
    radio.setCurrentLimit(60.0);
    radio.setDio1Action(onRadioReceive);
    state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
      DBG_PRINTF("LoRa RX start failed: %d\n", state);
      strlcpy(statusLine, "RX start failed", sizeof(statusLine));
    } else {
      radioReady = true;
      strlcpy(statusLine, "RX listening", sizeof(statusLine));
      DBG_PRINT("LoRa: receive mode active\n");
    }
  }

  startBle();
  updateDisplay();
  DBG_PRINTF("BLE name: %s, BLE KISS passkey: %06lu\n", BLE_NAME,
             static_cast<unsigned long>(blePairingPin));
  printBootStatus();
  if (trackerEnabled) {
    DBG_PRINT("Tracker restored ON from flash; sending startup status\n");
    sendTrackerStatus();
  }
}

void loop() {
  const bool prgState = digitalRead(PIN_PRG);
  if (previousPrgState == HIGH && prgState == LOW && millis() - lastButtonChange > 50) {
    lastButtonChange = millis();
    prgPressStarted = millis();
    prgLongActionDone = false;
    DBG_PRINTF("Button PRG pressed on page %u\n", displayPage);
  }
  if (previousPrgState == LOW && prgState == HIGH && millis() - lastButtonChange > 50) {
    lastButtonChange = millis();
    prgPressStarted = 0;
    if (!prgLongActionDone) {
      displayPage = (displayPage >= 5) ? 1 : displayPage + 1;
      if (displayPage == 2) updateBatteryReading();
      DBG_PRINTF("Button PRG: display page %u\n", displayPage);
      updateDisplay();
    }
  }
  previousPrgState = prgState;
  if (prgState == LOW && prgPressStarted != 0 && !prgLongActionDone &&
      millis() - prgPressStarted >= 5000) {
    if (displayPage == 4) {
      toggleTracker();
      prgLongActionDone = true;
    } else if (displayPage == 5) {
      enterDeepSleep();
    }
  }
  while (GPSSerial.available()) consumeGpsByte(static_cast<char>(GPSSerial.read()));
  handleSerialCommands();
  if (gpsFix && millis() - lastGpsFixAt > 5000) gpsFix = false;
  handleSmartBeaconing();
  if (millis() - lastBatteryRead >= 5000) updateBatteryReading();
  if (radioPacketPending) {
    radioPacketPending = false;
    uint8_t packet[MAX_RADIO_PACKET];
    size_t length = 0;
    int16_t result = radio.readData(packet, sizeof(packet));
    if (result == RADIOLIB_ERR_NONE) {
      length = radio.getPacketLength();
      if (length > sizeof(packet)) length = sizeof(packet);
      uint8_t kissAx25[300];
      size_t kissAx25Length = 0;
      String receivedTnc2;
      if (tnc2ToAx25(packet, length, kissAx25, kissAx25Length, &receivedTnc2)) {
        bool isOwnRecentPacket = false;
        for (size_t i = 0; i < 4; ++i) {
          if (recentTxTnc2[i].length() && receivedTnc2 == recentTxTnc2[i] &&
              millis() - recentTxAt[i] < 120000UL) {
            isOwnRecentPacket = true;
            break;
          }
        }
        if (isOwnRecentPacket) {
          strlcpy(statusLine, "Own TX echo ignored", sizeof(statusLine));
          DBG_PRINT("LoRa RX suppressed: matches a recent local TX\n");
        } else {
          DBG_PRINTF("LoRa RX: %u bytes, RSSI %.1f dBm, SNR %.1f dB\n",
                     static_cast<unsigned>(length), radio.getRSSI(), radio.getSNR());
          DBG_PRINTF("LoRa APRS RX TNC2: %s\n", receivedTnc2.c_str());
          handleIncomingAprsMessage(receivedTnc2);
          sendKissFrame(kissAx25 + 1, kissAx25Length - 1);
          strlcpy(statusLine, "RX APRS packet", sizeof(statusLine));
          DBG_PRINT("LoRa APRS RX forwarded to BLE KISS\n");
        }
      } else {
        strlcpy(statusLine, "RX format error", sizeof(statusLine));
        DBG_PRINT("LoRa RX ignored: missing 3C FF 01 marker or invalid TNC2\n");
      }
    } else if (result != RADIOLIB_ERR_CRC_MISMATCH) {
      DBG_PRINTF("LoRa RX error: %d\n", result);
    }
    radio.startReceive();
    updateDisplay();
  }
  if (millis() - lastDisplayUpdate >= 500) {
    lastDisplayUpdate = millis();
    updateDisplay();
  }
  delay(2);
}
