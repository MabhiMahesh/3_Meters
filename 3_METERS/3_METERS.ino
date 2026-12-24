#include <ModbusMaster.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <vector>
#include <string>
#include <EEPROM.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Update.h>
#include <base64.h>
#include <SPI.h>
#include <SD.h>
#include <AES.h>
#include <Crypto.h>  // For SHA-256
#include <SHA256.h>
#include "esp_heap_caps.h"
#include <Wire.h>
#include "RTClib.h"

byte hashedKey[32];
byte iv[16] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
                0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F };
byte ivDecrypt[16];
String encryptionKey = "qtKgwYMEsukW2bqUtGZd6eKJPxtGtN1Fn13xS0gb6DhSi0WPdBsjCh973d8eqSk";
bool securedMode = true;

bool warningOccured = false;

RTC_DS3231 rtc;

float EPSILON = 0.001;

const char *myDirPath = "/CCMS/Log";
char myFilePath[32];
String globalDateTime;

String gpsData;
String latitude;
String longitude;

unsigned long baseMillis = 0;
time_t baseEpoch = 0;

String deviceType = "3P-Basic";
String publishedDeviceTypeCode = "3";

// SD Card Pin Definitions
#define SD_CS_PIN 48  // SD Card uses HSPI pins
#define SD_CLK_PIN 39
#define SD_MOSI_PIN 47
#define SD_MISO_PIN 38

#define CHUNK_SIZE 512

// SD Card File Path Definitions
const char *dirPath = "/CCMS";
const char *filePath = "/CCMS/Meter_Readings.txt";

// Initialize SPI for SD Card
SPIClass spi2(HSPI);  //SD Card

/*Version URL*/
const char *version_url = "https://raw.githubusercontent.com/NandeepYadav/OTA_Repo/master/version.txt";
/*Firmware URL*/
const char *firmware_url = "https://raw.githubusercontent.com/NandeepYadav/OTA_Repo/master/OTA.ino.bin";
const char *server = "124.40.247.18";              // Your Spring Boot server
const char *versionResource = "/dblayer/version";  // Version check endpoint
const char *firmwareResource = "/dblayer/ota";     // Firmware update endpoint
const int port = 214;                              // Your server port

String MAC_ID;

unsigned long motorOffTime = 0;
unsigned long motorRestartInterval = 600000;
bool offByThreshold = false;

bool publishedReadingsOnce = false;

const char *keys[] = {
  "VRL", "VRU", "VYL", "VYU", "VBL", "VBU",
  "VRYL", "VRYU", "VYBL", "VYBU", "VBRL", "VBRU",
  "WATTSL", "WATTSU", "IRU", "IYU", "IBU",
  "VRLW", "VRUW", "VYLW", "VYUW", "VBLW", "VBUW",
  "VRYLW", "VRYUW", "VYBLW", "VYBUW", "VBRLW", "VBRUW",
  "WATTSLW", "WATTSUW", "IRUW", "IYUW", "IBUW", "INTERVAL", "SAMPRATE",
  "V1PL", "V1PU", "V1PLW", "V1PUW", "V2PL", "V2PU", "V2PLW", "V2PUW", "IU", "IUW",
  "PFL", "PFLW", "FRQU", "FRQL", "FRQUW", "FRQLW",
  "VTHDU", "ITHDU",
  "VDPU", "IDPU"
};

float VR_ = 0.0;
float VY_ = 0.0;
float VB_ = 0.0;
float VRY_ = 0.0;
float VYB_ = 0.0;
float VBR_ = 0.0;
float IR_ = 0.0;
float IY_ = 0.0;
float IB_ = 0.0;
float WT_ = 0.0;
float IAVG_ = 0.0;
float VLLAVG_ = 0.0;
float VLNAVG_ = 0.0;
float PF_ = 0.0;
float FRQ_ = 0.0;
float VHR_ = 0.0;
float VHY_ = 0.0;
float VHB_ = 0.0;
float IHR_ = 0.0;
float IHY_ = 0.0;
float IHB_ = 0.0;


float CrestVR_ = 0.0;
float CrestVY_ = 0.0;
float CrestVB_ = 0.0;
float CrestIR_ = 0.0;
float CrestIY_ = 0.0;
float CrestIB_ = 0.0;
float KFactorVR_ = 0.0;
float KFactorVY_ = 0.0;
float KFactorVB_ = 0.0;
float KFactorIR_ = 0.0;
float KFactorIY_ = 0.0;
float KFactorIB_ = 0.0;
float HarR3V_ = 0.0;
float HarY3V_ = 0.0;
float HarB3V_ = 0.0;
float HarR3I_ = 0.0;
float HarY3I_ = 0.0;
float HarB3I_ = 0.0;
float HarR5V_ = 0.0;
float HarY5V_ = 0.0;
float HarB5V_ = 0.0;
float HarR5I_ = 0.0;
float HarY5I_ = 0.0;
float HarB5I_ = 0.0;
float HarR7V_ = 0.0;
float HarY7V_ = 0.0;
float HarB7V_ = 0.0;
float HarR7I_ = 0.0;
float HarY7I_ = 0.0;
float HarB7I_ = 0.0;

float KVA_MAX_DEM_ = 0.0;
float VA_TOTAL_ = 0.0;

long count = 0;

/*Current firmware version*/
const String currentVersion = "2.6";

unsigned long previouslyPublishedMillis = 0;
unsigned long readingsPublishingInterval = 10;

unsigned long lastBreachDataPublishMillis = 0;
const unsigned long breachDataPublishInterval = 120000;
bool breachDataPublishedOnce = false;

unsigned long previouslySampledMillis = 0;
unsigned long readingsSamplingInterval = 100;

/* Readings related variables */
#define RXD2 2  // RS485 or RS232, Hardware Serial2
#define TXD2 1  // RS485 or RS232, Hardware Serial2
uint16_t au16data[16];
uint8_t result;
ModbusMaster node;

// JSY-MK-354 registers 256-595
uint16_t allRegs[340] = { 0 };
float wattstotal, disp_pf_avg, vatotal, varphase, vayphase, vabphase, vllavg, vryphase, vybphase, vbrphase, vlnavg, vrphase, vyphase, vbphase, iavg, irphase, iyphase, ibphase, freq, iewh, ievah, ilh, co2, tpfavg, wheb, vaheb, whdg, vahdg, vhrphase, vhyphase, vhbphase, ihrphase, ihyphase, ihbphase, pfavg;

#define EEPROM_SIZE 1024
#define OTA_URL_EEPROM_FROM 560
#define OTA_URL_EEPROM_TO 819
Preferences preferences;

#define TINY_GSM_MODEM_BG96  //worked for Quectel EC200
#define SerialAT Serial1
#define TINY_GSM_USE_GPRS true


#include <TinyGsmClient.h>  //https://github.com/vshymanskyy/TinyGSM
#include <ArduinoHttpClient.h>
#include <PubSubClient.h>

// Pin Definitions
#define RXD1 40      //4G MODULE RXD INTERNALLY CONNECTED, Hardware Serial 1
#define TXD1 41      //4G MODULE TXD INTERNALLY CONNECTED, Hardware Serial 1
#define powerPin 42  ////4G MODULE ESP32 PIN D4 CONNECTED TO POWER PIN OF EC200 CHIPSET, INTERNALLY CONNECTED
#define RXD2 2       // RS485 or RS232, Hardware Serial2
#define TXD2 1       // RS485 or RS232, Hardware Serial2

const int statusLED = 18;  // Onboard LED

char brokerBuffer[64];
char usernameBuffer[64];
char passwordBuffer[64];
char *broker;
char *username;
char *password;
uint16_t mqtt_port;

const char apn[] = "";  //APN automatically detects for 4G SIM IN MOST CASES, IF NOT DETECTED, THEN ENTER APN

#ifdef DUMP_AT_COMMANDS
#include <StreamDebugger.h>
StreamDebugger debugger(SerialAT, Serial);
TinyGsm modem(debugger);
#else
TinyGsm modem(SerialAT);
#endif

TinyGsmClient client(modem);

// One 3-phase readings message is larger than the 1460 bytes Quectel accepts
// in a single QISEND. Split the socket write so that one message still goes out.
class ChunkedModemClient : public Client {
public:
  explicit ChunkedModemClient(Client &inner)
    : inner(inner) {}
  int connect(IPAddress ip, uint16_t port) override {
    return inner.connect(ip, port);
  }
  int connect(const char *host, uint16_t port) override {
    return inner.connect(host, port);
  }
  size_t write(uint8_t b) override {
    return write(&b, 1);
  }
  size_t write(const uint8_t *buf, size_t size) override {
    size_t sent = 0;
    while (sent < size) {
      size_t n = size - sent;
      if (n > 1400) n = 1400;
      size_t wrote = inner.write(buf + sent, n);
      if (wrote != n) return sent + wrote;
      sent += wrote;
    }
    return sent;
  }
  int available() override {
    return inner.available();
  }
  int read() override {
    return inner.read();
  }
  int read(uint8_t *buf, size_t size) override {
    return inner.read(buf, size);
  }
  int peek() override {
    return inner.peek();
  }
  void flush() override {
    inner.flush();
  }
  void stop() override {
    inner.stop();
  }
  uint8_t connected() override {
    return inner.connected();
  }
  operator bool() override {
    return (bool)inner;
  }

private:
  Client &inner;
};

ChunkedModemClient mqttLink(client);
PubSubClient mqtt(mqttLink);
HttpClient http(client, server, port);

// Field setup. Each meter is slave:model:type:name
// model 354 = JSY-MK-354 (3-phase, two chunks), model 1039 = JSY-MK-1039 (one message).
// type is the number written in the 354 JSON: 3 = 3P-Basic, 4 = 3P-Adv.
#define MAX_METER_SETUPS 32
struct MeterSetup {
  uint8_t slaveId;
  uint16_t model;
  uint8_t typeCode;
  char name[24];
};
MeterSetup meterSetups[MAX_METER_SETUPS];
int meterSetupCount = 0;
bool singleDeviceMode = false;
enum DeviceSetupStep { SETUP_ASK_MODE,
                       SETUP_DONE };
DeviceSetupStep deviceSetupStep = SETUP_ASK_MODE;
uint8_t active354Slave = 1;
const char *DEFAULT_METERS = "1:354:3:Device1,2:1039:1:Device2,3:1039:1:Device3";

bool parseMeterSetup(const String &list) {
  MeterSetup temp[MAX_METER_SETUPS];
  int count = 0;
  int start = 0;

  while (start < list.length() && count < MAX_METER_SETUPS) {
    int comma = list.indexOf(',', start);
    if (comma < 0) comma = list.length();
    String item = list.substring(start, comma);
    item.trim();
    start = comma + 1;
    if (item.length() == 0) continue;

    int c1 = item.indexOf(':');
    int c2 = c1 < 0 ? -1 : item.indexOf(':', c1 + 1);
    int c3 = c2 < 0 ? -1 : item.indexOf(':', c2 + 1);
    if (c1 < 0 || c2 < 0 || c3 < 0) return false;

    int slave = item.substring(0, c1).toInt();
    int model = item.substring(c1 + 1, c2).toInt();
    int typeCode = item.substring(c2 + 1, c3).toInt();
    String name = item.substring(c3 + 1);
    name.trim();

    if (slave < 1 || slave > 247) return false;
    if (model != 354 && model != 1039) return false;
    if (typeCode < 1 || typeCode > 4) return false;
    if (name.length() == 0 || name.length() > 23) return false;
    for (int i = 0; i < count; i++) {
      if (temp[i].slaveId == slave) return false;
    }

    temp[count].slaveId = slave;
    temp[count].model = model;
    temp[count].typeCode = typeCode;
    name.toCharArray(temp[count].name, sizeof(temp[count].name));
    count++;
  }

  if (count == 0 || start < list.length()) return false;
  meterSetupCount = count;
  for (int i = 0; i < count; i++) meterSetups[i] = temp[i];
  return true;
}

void printMeterSetup() {
  for (int i = 0; i < meterSetupCount; i++) {
    Serial.printf("Device %d  %s  slave id %u\n",
                  i + 1,
                  meterSetups[i].model == 354 ? "3P" : "1P",
                  meterSetups[i].slaveId);
  }
}

bool addDevice(uint8_t deviceNo, const char *phase, uint8_t slaveId) {
  if (meterSetupCount >= MAX_METER_SETUPS) {
    Serial.println("Device group is full");
    return false;
  }
  if (deviceNo < 1) {
    Serial.println("Device number must be 1 or higher");
    return false;
  }
  if (slaveId < 1) {
    Serial.println("Slave id must be 1 or higher");
    return false;
  }
  for (int i = 0; i < meterSetupCount; i++) {
    if (meterSetups[i].slaveId == slaveId) {
      Serial.printf("Slave id %u is already in the group\n", slaveId);
      return false;
    }
  }

  MeterSetup &meter = meterSetups[meterSetupCount];
  meter.slaveId = slaveId;
  if (strcmp(phase, "3P") == 0 || strcmp(phase, "3") == 0) {
    meter.model = 354;
    meter.typeCode = 3;
  } else if (strcmp(phase, "1P") == 0 || strcmp(phase, "1") == 0) {
    meter.model = 1039;
    meter.typeCode = 1;
  } else {
    Serial.println("Phase must be 3 or 1");
    return false;
  }
  snprintf(meter.name, sizeof(meter.name), "Device%u", deviceNo);
  meterSetupCount++;
  Serial.printf("Device %u added\n", deviceNo);
  return true;
}

void finishDeviceSetup() {
  deviceSetupStep = SETUP_DONE;
  Serial.println("All devices added");
  printMeterSetup();

  String list;
  for (int i = 0; i < meterSetupCount; i++) {
    if (i > 0) list += ",";
    list += String(meterSetups[i].slaveId) + ":" + String(meterSetups[i].model) + ":" + String(meterSetups[i].typeCode) + ":" + meterSetups[i].name;
  }
  preferences.putString("METERS", list);
}

const char *meterNameForSlave(uint8_t slaveId) {
  for (int i = 0; i < meterSetupCount; i++) {
    if (meterSetups[i].slaveId == slaveId) return meterSetups[i].name;
  }
  return "";
}

const char *deviceTypeForSlave(uint8_t slaveId) {
  for (int i = 0; i < meterSetupCount; i++) {
    if (meterSetups[i].slaveId != slaveId) continue;
    return (meterSetups[i].typeCode == 3 || meterSetups[i].typeCode == 4) ? "3" : "1";
  }
  if (publishedDeviceTypeCode == "3" || publishedDeviceTypeCode == "4") return "3";
  return "1";
}

bool saveMeterSetupList(const String &list) {
  if (!parseMeterSetup(list)) {
    Serial.println("Meter setup rejected. Use slave:model:type:name,...");
    return false;
  }
  preferences.putString("METERS", list);
  printMeterSetup();
  Serial.println("Meter setup saved");
  return true;
}

const char *deviceTypeNameFromCode(uint8_t code) {
  if (code == 1) return "1P-Basic";
  if (code == 2) return "1P-Adv";
  if (code == 4) return "3P-Adv";
  return "3P-Basic";
}

String readBuffer;
String doorStatus = "Open";

const char *phoneNumber = "+919041704179";  // Format: +91 followed by 10-digit Indian mobile number

StaticJsonDocument<1024> eventIds;
StaticJsonDocument<1024> deviceTypes;

void setDeviceTypes() {
  deviceTypes["1P-Basic"] = "1";
  deviceTypes["1P-Adv"] = "2";
  deviceTypes["3P-Basic"] = "3";
  deviceTypes["3P-Adv"] = "4";
}

void setEventIds() {
  eventIds["VR_HIGH"] = 1;
  eventIds["VY_HIGH"] = 1;
  eventIds["VB_HIGH"] = 1;
  eventIds["VRY_HIGH"] = 1;
  eventIds["VYB_HIGH"] = 1;
  eventIds["VBR_HIGH"] = 1;

  eventIds["VR_LOW"] = 2;
  eventIds["VY_LOW"] = 2;
  eventIds["VB_LOW"] = 2;
  eventIds["VRY_LOW"] = 2;
  eventIds["VYB_LOW"] = 2;
  eventIds["VBR_LOW"] = 2;

  eventIds["IR_HIGH"] = 5;
  eventIds["IY_HIGH"] = 5;
  eventIds["IB_HIGH"] = 5;

  eventIds["WATTS_HIGH"] = 6;

  eventIds["IHR_HIGH"] = 9;
  eventIds["IHY_HIGH"] = 9;
  eventIds["IHB_HIGH"] = 9;

  eventIds["VHR_HIGH"] = 10;
  eventIds["VHY_HIGH"] = 10;
  eventIds["VHB_HIGH"] = 10;

  eventIds["PF_LOW"] = 11;

  eventIds["FRQ_LOW"] = 12;
  eventIds["FRQ_HIGH"] = 13;
}

void syncTimeFromSIM() {
  if (modem.isNetworkConnected()) {

    String dt = modem.getGSMDateTime(DATE_FULL);

    struct tm t = {};

    sscanf(dt.c_str(),
           "%d/%d/%d,%d:%d:%d",
           &t.tm_year,
           &t.tm_mon,
           &t.tm_mday,
           &t.tm_hour,
           &t.tm_min,
           &t.tm_sec);

    t.tm_year -= 1900;
    t.tm_mon -= 1;

    baseEpoch = mktime(&t);
    baseMillis = millis();

    // FORMAT DATETIME
    char buffer[50];

    sprintf(buffer,
            "%02d-%02d-%04d %02d:%02d:%02d",
            t.tm_mday,
            t.tm_mon + 1,
            t.tm_year + 1900,
            t.tm_hour,
            t.tm_min,
            t.tm_sec);

    Serial.println("Formatted DateTime from SIM:");
    Serial.println(buffer);
  }
}

void setup() {

  // Enable the 4G chipset
  pinMode(powerPin, OUTPUT);
  digitalWrite(powerPin, LOW);
  pinMode(statusLED, OUTPUT);
  digitalWrite(statusLED, HIGH);  //turn statusLED On or Off as per your application scenario
  delay(3000);

  // Initialize Serial Communication
  Serial.begin(115200);                            //Default Serial Monitor
  SerialAT.begin(115200, SERIAL_8N1, RXD1, TXD1);  //Serial 1 for 4G
  // Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);     //Serial 2 for RS485 / RS232
  Serial0.begin(9600);  // Data Acquisition of Analog/Digital Channels
  delay(10);
  Serial.println("Vajravegha....");

  Wire.begin(5, 4);  // this is essential
  delay(100);
  // Fetch RTC Data
  if (!rtc.begin()) {
    Serial.println("RTC initialization failed!");
    //return; //CHECK RETURN FOR BOTH SD AND RTC
  } else {
    // rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    delay(100);
    Serial.println("RTC initialized.");
    // DateTime now = rtc.now();
    // String timestamp = now.timestamp(DateTime::TIMESTAMP_FULL);
    // Serial.print("RTC Time: ");
    // Serial.println(timestamp);
  }

  check4Gmodule();
  //enableGPS();

  /////////////////////////////
  syncTimeFromSIM();
  /////////////////////////////

  mqtt.setServer(broker, mqtt_port);
  mqtt.setBufferSize(8192);
  mqtt.setCallback(mqttCallback);

  Serial0.begin(9600);  // Data Acquisition of Analog/Digital Channels
  delay(100);
  Serial.println("Reset MS51 controller");
  Serial0.println("RSTDATA");  //sending RESET command to MS51 controller
  delay(1000);
  readBuffer = Serial0.readStringUntil('\n');
  Serial.println(readBuffer);

  /* Readings Related */
  Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);
  // Serial2.setTimeout(500);  // 500ms timeout - gives PN8700 enough time to respond to all registers
  node.begin(Serial2);

  // Initialize EEPROM
  if (!EEPROM.begin(EEPROM_SIZE)) {
    Serial.println("Failed to initialize EEPROM");
    return;
  }

  WiFi.begin();
  delay(1000);
  MAC_ID = WiFi.macAddress();
  Serial.print("ESP32 MAC Address: ");
  Serial.println(MAC_ID);

  preferences.begin("storage", false);
  /***************************************************/
  preferences.putInt("VRL_FROM", 0);
  preferences.putInt("VRL_TO", 9);

  preferences.putInt("VRU_FROM", 10);
  preferences.putInt("VRU_TO", 19);

  preferences.putInt("VYL_FROM", 20);
  preferences.putInt("VYL_TO", 29);

  preferences.putInt("VYU_FROM", 30);
  preferences.putInt("VYU_TO", 39);

  preferences.putInt("VBL_FROM", 40);
  preferences.putInt("VBL_TO", 49);

  preferences.putInt("VBU_FROM", 50);
  preferences.putInt("VBU_TO", 59);

  preferences.putInt("VRYL_FROM", 60);
  preferences.putInt("VRYL_TO", 69);

  preferences.putInt("VRYU_FROM", 70);
  preferences.putInt("VRYU_TO", 79);

  preferences.putInt("VYBL_FROM", 80);
  preferences.putInt("VYBL_TO", 89);

  preferences.putInt("VYBU_FROM", 90);
  preferences.putInt("VYBU_TO", 99);

  preferences.putInt("VBRL_FROM", 100);
  preferences.putInt("VBRL_TO", 109);

  preferences.putInt("VBRU_FROM", 110);
  preferences.putInt("VBRU_TO", 119);

  preferences.putInt("WATTSL_FROM", 120);
  preferences.putInt("WATTSL_TO", 129);

  preferences.putInt("WATTSU_FROM", 130);
  preferences.putInt("WATTSU_TO", 139);

  preferences.putInt("IRU_FROM", 140);
  preferences.putInt("IRU_TO", 149);

  preferences.putInt("IYU_FROM", 150);
  preferences.putInt("IYU_TO", 159);

  preferences.putInt("IBU_FROM", 160);
  preferences.putInt("IBU_TO", 169);
  /***************************************************/
  preferences.putInt("VRLW_FROM", 170);
  preferences.putInt("VRLW_TO", 179);

  preferences.putInt("VRUW_FROM", 180);
  preferences.putInt("VRUW_TO", 189);

  preferences.putInt("VYLW_FROM", 190);
  preferences.putInt("VYLW_TO", 199);

  preferences.putInt("VYUW_FROM", 200);
  preferences.putInt("VYUW_TO", 209);

  preferences.putInt("VBLW_FROM", 210);
  preferences.putInt("VBLW_TO", 219);

  preferences.putInt("VBUW_FROM", 220);
  preferences.putInt("VBUW_TO", 229);

  preferences.putInt("VRYLW_FROM", 230);
  preferences.putInt("VRYLW_TO", 239);

  preferences.putInt("VRYUW_FROM", 240);
  preferences.putInt("VRYUW_TO", 249);

  preferences.putInt("VYBLW_FROM", 250);
  preferences.putInt("VYBLW_TO", 259);

  preferences.putInt("VYBUW_FROM", 260);
  preferences.putInt("VYBUW_TO", 269);

  preferences.putInt("VBRLW_FROM", 270);
  preferences.putInt("VBRLW_TO", 279);

  preferences.putInt("VBRUW_FROM", 280);
  preferences.putInt("VBRUW_TO", 289);

  preferences.putInt("WATTSLW_FROM", 290);
  preferences.putInt("WATTSLW_TO", 299);

  preferences.putInt("WATTSUW_FROM", 300);
  preferences.putInt("WATTSUW_TO", 309);

  preferences.putInt("IRUW_FROM", 310);
  preferences.putInt("IRUW_TO", 319);

  preferences.putInt("IYUW_FROM", 320);
  preferences.putInt("IYUW_TO", 329);

  preferences.putInt("IBUW_FROM", 330);
  preferences.putInt("IBUW_TO", 339);

  preferences.putInt("INTERVAL_FROM", 340);
  preferences.putInt("INTERVAL_TO", 349);

  preferences.putInt("SAMPRATE_FROM", 350);
  preferences.putInt("SAMPRATE_TO", 359);

  preferences.putInt("V1PU_FROM", 360);
  preferences.putInt("V1PU_TO", 369);
  preferences.putInt("V1PL_FROM", 370);
  preferences.putInt("V1PL_TO", 379);

  preferences.putInt("V1PUW_FROM", 380);
  preferences.putInt("V1PUW_TO", 389);
  preferences.putInt("V1PLW_FROM", 390);
  preferences.putInt("V1PLW_TO", 399);

  preferences.putInt("V2PU_FROM", 400);
  preferences.putInt("V2PU_TO", 409);
  preferences.putInt("V2PL_FROM", 410);
  preferences.putInt("V2PL_TO", 419);

  preferences.putInt("V2PUW_FROM", 420);
  preferences.putInt("V2PUW_TO", 429);
  preferences.putInt("V2PLW_FROM", 430);
  preferences.putInt("V2PLW_TO", 439);

  preferences.putInt("IU_FROM", 440);
  preferences.putInt("IU_TO", 449);

  preferences.putInt("IUW_FROM", 450);
  preferences.putInt("IUW_TO", 459);

  preferences.putInt("PFL_FROM", 460);
  preferences.putInt("PFL_TO", 469);
  preferences.putInt("PFLW_FROM", 470);
  preferences.putInt("PFLW_TO", 479);

  preferences.putInt("FRQU_FROM", 480);
  preferences.putInt("FRQU_TO", 489);
  preferences.putInt("FRQL_FROM", 490);
  preferences.putInt("FRQL_TO", 499);
  preferences.putInt("FRQUW_FROM", 500);
  preferences.putInt("FRQUW_TO", 509);
  preferences.putInt("FRQLW_FROM", 510);
  preferences.putInt("FRQLW_TO", 519);

  preferences.putInt("VTHDU_FROM", 520);
  preferences.putInt("VTHDU_TO", 529);

  preferences.putInt("ITHDU_FROM", 530);
  preferences.putInt("ITHDU_TO", 539);

  preferences.putInt("VDPU_FROM", 540);
  preferences.putInt("VDPU_TO", 549);

  preferences.putInt("IDPU_FROM", 550);
  preferences.putInt("IDPU_TO", 559);

  /***************************************************/

  preferences.putString("VRL", readEEPROM(0, 9));
  preferences.putString("VRU", readEEPROM(10, 19));
  preferences.putString("VYL", readEEPROM(20, 29));
  preferences.putString("VYU", readEEPROM(30, 39));
  preferences.putString("VBL", readEEPROM(40, 49));
  preferences.putString("VBU", readEEPROM(50, 59));
  preferences.putString("VRYL", readEEPROM(60, 69));
  preferences.putString("VRYU", readEEPROM(70, 79));
  preferences.putString("VYBL", readEEPROM(80, 89));
  preferences.putString("VYBU", readEEPROM(90, 99));
  preferences.putString("VBRL", readEEPROM(100, 109));
  preferences.putString("VBRU", readEEPROM(110, 119));
  preferences.putString("WATTSL", readEEPROM(120, 129));
  preferences.putString("WATTSU", readEEPROM(130, 139));
  preferences.putString("IRU", readEEPROM(140, 149));
  preferences.putString("IYU", readEEPROM(150, 159));
  preferences.putString("IBU", readEEPROM(160, 169));

  preferences.putString("VRLW", readEEPROM(170, 179));
  preferences.putString("VRUW", readEEPROM(180, 189));
  preferences.putString("VYLW", readEEPROM(190, 199));
  preferences.putString("VYUW", readEEPROM(200, 209));
  preferences.putString("VBLW", readEEPROM(210, 219));
  preferences.putString("VBUW", readEEPROM(220, 229));
  preferences.putString("VRYLW", readEEPROM(230, 239));
  preferences.putString("VRYUW", readEEPROM(240, 249));
  preferences.putString("VYBLW", readEEPROM(250, 259));
  preferences.putString("VYBUW", readEEPROM(260, 269));
  preferences.putString("VBRLW", readEEPROM(270, 279));
  preferences.putString("VBRUW", readEEPROM(280, 289));
  preferences.putString("WATTSLW", readEEPROM(290, 299));
  preferences.putString("WATTSUW", readEEPROM(300, 309));
  preferences.putString("IRUW", readEEPROM(310, 319));
  preferences.putString("IYUW", readEEPROM(320, 329));
  preferences.putString("IBUW", readEEPROM(330, 339));

  preferences.putString("INTERVAL", readEEPROM(340, 349));
  preferences.putString("SAMPRATE", readEEPROM(350, 359));

  preferences.putString("V1PU", readEEPROM(360, 369));
  preferences.putString("V1PL", readEEPROM(370, 379));
  preferences.putString("V1PUW", readEEPROM(380, 389));
  preferences.putString("V1PLW", readEEPROM(390, 399));

  preferences.putString("V2PU", readEEPROM(400, 409));
  preferences.putString("V2PL", readEEPROM(410, 419));
  preferences.putString("V2PUW", readEEPROM(420, 429));
  preferences.putString("V2PLW", readEEPROM(430, 439));

  preferences.putString("IU", readEEPROM(440, 449));
  preferences.putString("IUW", readEEPROM(450, 459));

  preferences.putString("PFL", readEEPROM(460, 469));
  preferences.putString("PFLW", readEEPROM(470, 479));

  preferences.putString("FRQU", readEEPROM(480, 489));
  preferences.putString("FRQL", readEEPROM(490, 499));
  preferences.putString("FRQUW", readEEPROM(500, 509));
  preferences.putString("FRQLW", readEEPROM(510, 519));

  preferences.putString("VTHDU", readEEPROM(520, 529));

  preferences.putString("ITHDU", readEEPROM(530, 539));

  preferences.putString("VDPU", readEEPROM(540, 549));

  preferences.putString("IDPU", readEEPROM(550, 559));

  setEventIds();
  setDeviceTypes();

  // Initialize SD Card
  if (initSDCard()) {
    String dtString = globalDateTime = getDateTime();
    const char *dt = dtString.c_str();
    Serial.print("deleting date time : ");
    Serial.println(dt);
    if (getFileNameFromDateTime(dt, myFilePath, sizeof(myFilePath))) {
      // Serial.println(myFilePath);
      createDir(SD, myDirPath);
      deleteOldLogFiles(SD, myDirPath, dt);
    }
  } else {
    Serial.println("SD Card initialization failed!");
  }
  // Read the file
  // readFile(SD, filePath);
  // Append to the file
  // appendFile(SD, filePath, "This is appended text.");
  // Read the file again
  // readFile(SD, filePath);
  // List directory contents
  // listDir(SD, "/", 0);

  hashKey(encryptionKey.c_str(), hashedKey, encryptionKey.length());
  memcpy(ivDecrypt, iv, 16);

  deviceSetupStep = SETUP_ASK_MODE;
  Serial.println("Device setup will be loaded from the database");
}

// ------------------ SET RTC FROM STRING ------------------
void setRTCFromString(String dt) {
  int year, month, day, hour, minute, second;

  int parsed = sscanf(dt.c_str(), "%d/%d/%d %d:%d:%d",
                      &year, &month, &day,
                      &hour, &minute, &second);

  if (parsed == 6) {

    // Basic validation
    if (year < 2023 || month > 12 || day > 31 || hour > 23 || minute > 59 || second > 59) {
      Serial.println("Invalid Date-Time Values!");
      return;
    }

    rtc.adjust(DateTime(year, month, day, hour, minute, second));

    Serial.println("RTC Updated Successfully!");
    Serial.println(dt);

  } else {
    Serial.println("Invalid Date-Time Format!");
  }
}

void loop() {
  // Write your code here to run Repaetedly.
  // Serial.println("Version " + String(currentVersion));

  /* Make sure GPRS/EPS is still connected */
  checkGPRS();

  if (modem.isGprsConnected() && deviceSetupStep != SETUP_DONE) {
    getDeviceConfig();
  }

  if (deviceSetupStep == SETUP_DONE) {
    if (!mqtt.connected()) {
      connectToMQTT();
    } else {
      // Serial.println("=== MQTT CONNECTED ===");
      mqtt.loop();
    }
    readAndPublishParams();
  }
  autoRestart();
  // getGPSLocation();
  // printMemoryInfo();
}

void autoRestart() {
  if (offByThreshold && millis() - motorOffTime >= motorRestartInterval) {
    // Serial0.println("RL2ON");
    // Serial.println("RL2ON");
    // delay(500);
    Serial0.println("RL1OFF");
    Serial.println("RL1OFF");
    delay(500);
    disableAutoRestart();
  }
}

void checkGPRS() {
  if (!modem.isGprsConnected()) {
    Serial.println("GPRS disconnected!");
    Serial.print(F("Connecting to "));
    Serial.print(apn);
    if (!modem.gprsConnect(apn)) {
      Serial.println(" fail");
      delay(10000);
      return;
    }
    if (modem.isGprsConnected()) {
      Serial.println("GPRS reconnected");
    }
  }
}

void check4Gmodule() {
  Serial.println("\nconfiguring 4G Module. Kindly wait");
  delay(5000);

  // Restart takes quite some time
  // To skip it, call init() instead of restart()
  DBG("Initializing modem...");
  if (!modem.init()) {
    DBG("Failed to restart modem");
    return;
  }
  // Restart takes quite some time
  // To skip it, call init() instead of restart()

  String name = modem.getModemName();
  DBG("Modem Name:", name);  // Quectel EC200U


  String modemInfo = modem.getModemInfo();
  DBG("Modem Info:", modemInfo);  // Quectel EC200U Revision: EC200UCNAAR03A03M08

  Serial.println("Waiting for network...");
  if (!modem.waitForNetwork()) {
    Serial.println(" fail");
    delay(10000);
    return;
  }
  Serial.println(" success");
  delay(15000);
  if (modem.isNetworkConnected()) {
    Serial.println("Connected to Network");
  } else
    Serial.println("No Network");


  // GPRS connection parameters are usually set after network registration
  Serial.print(F("Connecting to 4G"));
  Serial.print(apn);
  if (!modem.gprsConnect(apn)) {
    Serial.println(" failed");
    return;
  }
  Serial.println(" success");

  if (modem.isGprsConnected()) {
    Serial.println("LTE Internet connected");
    // if (
    // checkForUpdate();
    //   ) {
    //   performOTA();
    // } else {
    //   Serial.println("Already running the latest firmware.");
    // }
    // Check version if modem is connected
    // checkVersion();
    setRTCFromString(getDateTime());
    // MQTT broker + device mode come from GetDeviceConfig in loop
    setMqttCredsHost();
    mqtt.setServer(broker, mqtt_port);
  } else {
    Serial.println("No LTE Internet");
  }
}

void fetchMqttCreds() {
  Serial.println("Fetching MQTT credentials...");

  const char *credsHost = "ccmsurl-env.eba-ubemb93t.ap-south-1.elasticbeanstalk.com";
  const int credsPort = 80;               // your server port
  const char *credsPath = "/creds/mqtt";  // API endpoint

  HttpClient credsHttp(client, credsHost, credsPort);

  credsHttp.beginRequest();
  credsHttp.get(credsPath);
  credsHttp.endRequest();

  int statusCode = credsHttp.responseStatusCode();
  Serial.print("Status code: ");
  Serial.println(statusCode);

  if (statusCode == 200) {
    String response = credsHttp.responseBody();  // <-- only the body
    response.trim();
    Serial.print("Received MQTT creds: ");
    Serial.println(response);
    setMqttCreds(response);
  } else {
    Serial.println("Failed to fetch MQTT creds");
  }
}

void getMqttCreds() {
  Serial.println("Fetching MQTT credentials...");

  const char server[] = "124.40.247.18";
  const int port = 215;               // your server port
  const char URL[] = "/dblayer/mqtt";  // API endpoint

  HttpClient credsHttp(client, server, port);

  credsHttp.beginRequest();
  credsHttp.get(URL);
  credsHttp.endRequest();

  int statusCode = credsHttp.responseStatusCode();
  Serial.print("Status code: ");
  Serial.println(statusCode);

  if (statusCode == 200) {
    String response = credsHttp.responseBody();  // <-- only the body
    response.trim();
    Serial.print("Received MQTT creds: ");
    Serial.println(response);
    setMqttCreds(response);
  } else {
    Serial.println("Failed to fetch MQTT creds");
  }
}

unsigned long lastSetupFetchMillis = 0;

void useDefaultMeters() {
  singleDeviceMode = false;
  if (!parseMeterSetup(DEFAULT_METERS)) {
    Serial.println("Default meter list was rejected");
    return;
  }
  deviceSetupStep = SETUP_DONE;
  Serial.println("No endpoint response. Using default meters");
  printMeterSetup();
}

// Response:
// broker,port,username,password,otaUrl,S,3
// broker,port,username,password,otaUrl,M,3,{Device1,3P,1},{Device2,1P,2},{Device3,1P,3}
// otaUrl optional: broker,port,username,password,S,3
bool getDeviceConfig() {

  // Check connection
  if (!modem.isGprsConnected()) return true;

  // API call every 5 seconds
  if (millis() - lastSetupFetchMillis < 5000) return true;

  lastSetupFetchMillis = millis();

  Serial.println("Get device config...");

  const char *host = "124.40.247.18";
  const int port = 214;
  String path = "/dblayer/GetDeviceConfig/" + MAC_ID;

  Serial.print("Host: ");
  Serial.println(host);
  Serial.print("Port: ");
  Serial.println(port);
  Serial.print("Path: ");
  Serial.println(path);

  unsigned long started = millis();
  HttpClient http(client, host, port);
  http.setHttpResponseTimeout(5000);
  loopMqttWithoutSerialLog();

  String auth = "max24:max24";
  String encodedAuth = base64::encode(auth);
  http.beginRequest();
  http.get(path);
  http.sendHeader("Authorization", "Basic " + encodedAuth);
  http.endRequest();

  int statusCode = http.responseStatusCode();
  String body = http.responseBody();
  body.trim();

  if (statusCode != 200 || body.length() == 0) {
    unsigned long waited = millis() - started;
    if (waited < 5000) delay(5000 - waited);
  }

  Serial.print("Response: ");
  Serial.println(body);
  Serial.print("Status code: ");
  Serial.println(statusCode);

  if (statusCode != 200 || body.length() == 0) {
    setMqttCredsHost();
    mqtt.setServer(broker, mqtt_port);
    useDefaultMeters();
    return true;
  }

  // MQTT: broker,port,username,password  then  mode payload
  int c1 = body.indexOf(',');
  int c2 = (c1 < 0) ? -1 : body.indexOf(',', c1 + 1);
  int c3 = (c2 < 0) ? -1 : body.indexOf(',', c2 + 1);
  int c4 = (c3 < 0) ? -1 : body.indexOf(',', c3 + 1);

  if (c1 < 0 || c2 < 0 || c3 < 0 || c4 < 0) {
    Serial.println("Invalid GetDeviceConfig format (MQTT + mode required)");
    setMqttCredsHost();
    mqtt.setServer(broker, mqtt_port);
    useDefaultMeters();
    return true;
  }

  String mqttPart = body.substring(0, c4);
  String afterMqtt = body.substring(c4 + 1);
  afterMqtt.trim();

  setMqttCreds(mqttPart);
  mqtt.setServer(broker, mqtt_port);

  // Optional OTA link before mode (S/M), stored in EEPROM
  String modeBody = afterMqtt;
  String otaUrl = "";
  if (!(afterMqtt.startsWith("S,") || afterMqtt.startsWith("M,") || afterMqtt.equals("S") || afterMqtt.equals("M"))) {
    int sPos = afterMqtt.indexOf(",S,");
    int mPos = afterMqtt.indexOf(",M,");
    int modeAt = -1;
    if (sPos >= 0 && (mPos < 0 || sPos < mPos)) modeAt = sPos;
    else if (mPos >= 0) modeAt = mPos;

    if (modeAt >= 0) {
      otaUrl = afterMqtt.substring(0, modeAt);
      otaUrl.trim();
      modeBody = afterMqtt.substring(modeAt + 1);
      modeBody.trim();
    }
  }

  if (otaUrl.length() > 0) {
    writeEEPROM(OTA_URL_EEPROM_FROM, OTA_URL_EEPROM_TO, otaUrl);
    Serial.print("OTA link saved to EEPROM: ");
    Serial.println(otaUrl);
  } else {
    Serial.println("No OTA link in GetDeviceConfig response");
  }

  // Separate mode and remaining data
  int comma = modeBody.indexOf(',');

  String mode = comma < 0 ? modeBody : modeBody.substring(0, comma);
  String rest = "";

  if (comma >= 0) {
    rest = modeBody.substring(comma + 1);
  }

  mode.trim();
  mode.toUpperCase();
  rest.trim();

  // SINGLE DEVICE MODE
  if (mode == "S") {

    if (rest != "1" && rest != "2" && rest != "3" && rest != "4") {
      Serial.println("Device type was not loaded");
      publishError("0", "Get Device Config Api Error");
      return false;
    }

    singleDeviceMode = true;
    publishedDeviceTypeCode = rest;
    active354Slave = 1;

    if (rest == "1") deviceType = "1P-Basic";
    else if (rest == "2") deviceType = "1P-Adv";
    else if (rest == "4") deviceType = "3P-Adv";
    else deviceType = "3P-Basic";

    deviceSetupStep = SETUP_DONE;

    Serial.print("response = ");
    Serial.println(rest);

    return true;
  }

  // MULTIPLE DEVICE MODE
  if (mode != "M") {
    useDefaultMeters();
    return true;
  }

  singleDeviceMode = false;

  // Get number of devices
  int countComma = rest.indexOf(',');

  if (countComma < 0) {
    publishError("0", "Get Device Config Api Error");
    return false;
  }

  String countText = rest.substring(0, countComma);
  countText.trim();

  int numberOfDevices = countText.toInt();
  // check the numbers is in valid format
  if (numberOfDevices < 1 ||numberOfDevices > MAX_METER_SETUPS ||String(numberOfDevices) != countText) {
    Serial.println("Invalid device count");
    publishError("0", "Get Device Config Api Error");
    return false;
  }

  Serial.printf("Number of devices: %d\n", numberOfDevices);

  meterSetupCount = 0;

  // Start reading device details
  int searchPosition = countComma + 1;

  // Add devices according to backend count
  for (int deviceNo = 1; deviceNo <= numberOfDevices; deviceNo++) {

    // Find the next device information
    int start = rest.indexOf('{', searchPosition);
    int end = rest.indexOf('}', start);

    if (start < 0 || end < 0) {
      Serial.printf("Device %d details not found\n", deviceNo);
      meterSetupCount = 0;
      publishError("0", "Get Device Config Api Error");
      return false;
    }

    // Extract device information
    String device = rest.substring(start + 1, end);

    // Separate name, type and slave ID
    int firstComma = device.indexOf(',');
    int secondComma = device.indexOf(',', firstComma + 1);

    if (firstComma < 0 || secondComma < 0) {
      meterSetupCount = 0;
      publishError("0", "Get Device Config Api Error");
      return false;
    }

    String name = device.substring(0, firstComma);
    String phase = device.substring(firstComma + 1, secondComma);
    String slaveText = device.substring(secondComma + 1);

    name.trim();
    phase.trim();
    phase.toUpperCase();
    slaveText.trim();

    // Check device type
    String phaseCode = "";

    if (phase == "3P" || phase == "3") {
      phaseCode = "3P";
    }
    else if (phase == "1P" || phase == "1") {
      phaseCode = "1P";
    }

    // Convert slave ID into number
    int slaveId = slaveText.toInt();

    // Validate device details
    if (name.length() == 0 ||name.length() > 23 ||phaseCode == "" ||slaveId < 1 ||slaveId > 247 ||String(slaveId) != slaveText) {
      Serial.printf("Invalid device %d\n", deviceNo);
      meterSetupCount = 0;
      publishError("0", "Get Device Config Api Error");
      return false;
    }

    // Add device
    if (!addDevice(deviceNo, phaseCode.c_str(), (uint8_t)slaveId)) {

      Serial.printf("Device %d was not added\n", deviceNo);
      meterSetupCount = 0;
      publishError("0", "Get Device Config Api Error");
      return false;
    }

    // Save device name
    name.toCharArray(
      meterSetups[meterSetupCount - 1].name,
      sizeof(meterSetups[meterSetupCount - 1].name)
    );

    Serial.printf("Added Device %d: %s, %s, Slave ID: %d\n",
                  deviceNo, name.c_str(), phaseCode.c_str(), slaveId);

    // Move to next device
    searchPosition = end + 1;
  }

  // Complete device setup
  finishDeviceSetup();

  Serial.println("All devices added successfully");

  return true;
}

// void publishError(String errorCode, String errorType) {
//   DynamicJsonDocument error_doc(512);
//   error_doc["id"] = MAC_ID;
//   error_doc["info"] = "Error";
//   error_doc["errorType"] = errorType;
//   error_doc["errorCode"] = errorCode;
//   error_doc["dateTime"] = getDateTime();
//   String error_Str;
//   serializeJson(error_doc, error_Str);
//   Serial.print(errorType);
//   Serial.println(error_Str);
//   if (securedMode) {
//     error_Str = initiateEncryption(error_Str);
//   }
//   if (!mqtt.connected()) {
//     connectToMQTT();
//   } else {
//     mqtt.loop();
//   }
//   if (mqtt.connected()) {
//     mqtt.publish("pqm_error", error_Str.c_str());
//   } else {
//     Serial.print("MQTT not connected. Cannot publish ");
//     Serial.println(errorType);
//   }
// }
void publishError(String errorCode, String errorDescription) {

  DynamicJsonDocument error_doc(512);

  error_doc["deviceId"] = MAC_ID;
  error_doc["errorCode"] = errorCode;
  error_doc["errorDescription"] = errorDescription;
  error_doc["dateTime"] = getCurrentTime();

  String error_Str;
  serializeJson(error_doc, error_Str);

  Serial.println("ERROR DETECTED:");
  Serial.println(error_Str);

  if (securedMode) {
    error_Str = initiateEncryption(error_Str);
  }

  if (mqtt.connected()) {
    if (mqtt.publish("pqm_error", error_Str.c_str())) {
      Serial.println("Error published successfully.");
    } else {
      Serial.println("Error publishing failed.");
    }
  } else {
    Serial.println("MQTT disconnected. Error pending.");
    // Store the error and retry after MQTT reconnect.
  }
}

void publishMeterError(uint8_t slaveId, const char *name, String errorCode, String errorDescription) {
  DynamicJsonDocument error_doc(512);
  error_doc["id"] = MAC_ID;
  error_doc["info"] = "Error";
  error_doc["dateTime"] = getCurrentTime();
  error_doc["errorType"] = errorDescription;
  error_doc["errorCode"] = errorCode;
  error_doc["slaveId"] = slaveId;
  error_doc["name"] = (name != nullptr && name[0] != '\0') ? name : "Device1";

  String error_Str;
  serializeJson(error_doc, error_Str);
  Serial.println("ERROR DETECTED:");
  Serial.println(error_Str);
  if (securedMode) error_Str = initiateEncryption(error_Str);
  if (mqtt.connected()) mqtt.publish("pqm_error", error_Str.c_str());
}

void loopMqttWithoutSerialLog() {
  if (mqtt.connected()) {
    mqtt.loop();
  }
}

void setMqttCreds(String response) {
  int firstComma = response.indexOf(',');
  int secondComma = response.indexOf(',', firstComma + 1);
  int thirdComma = response.indexOf(',', secondComma + 1);

  if (firstComma > 0 && secondComma > 0 && thirdComma > 0) {
    String brokerStr = response.substring(0, firstComma);
    String portStr = response.substring(firstComma + 1, secondComma);
    String usernameStr = response.substring(secondComma + 1, thirdComma);
    String passwordStr = response.substring(thirdComma + 1);

    brokerStr.toCharArray(brokerBuffer, sizeof(brokerBuffer));
    usernameStr.toCharArray(usernameBuffer, sizeof(usernameBuffer));
    passwordStr.toCharArray(passwordBuffer, sizeof(passwordBuffer));

    broker = brokerBuffer;
    mqtt_port = (uint16_t)portStr.toInt();
    username = usernameBuffer;
    password = passwordBuffer;

    Serial.print("Broker: ");
    Serial.println(broker);
    Serial.print("Port: ");
    Serial.println(mqtt_port);
    Serial.print("Username: ");
    Serial.println(username);
    Serial.print("Password: ");
    Serial.println(password);
  } else {
    Serial.println("Invalid response format!");
  }
}

void setMqttCredsHost() {
  String brokerStr = "mqtt.remsmartsystems.com";
  String portStr = "215";
  String usernameStr = "ttbs";
  String passwordStr = "ttbs@123";

  brokerStr.toCharArray(brokerBuffer, sizeof(brokerBuffer));
  usernameStr.toCharArray(usernameBuffer, sizeof(usernameBuffer));
  passwordStr.toCharArray(passwordBuffer, sizeof(passwordBuffer));

  broker = brokerBuffer;
  mqtt_port = (uint16_t)portStr.toInt();
  username = usernameBuffer;
  password = passwordBuffer;

  Serial.print("Broker: ");
  Serial.println(broker);
  Serial.print("Port: ");
  Serial.println(mqtt_port);
  Serial.print("Username: ");
  Serial.println(username);
  Serial.print("Password: ");
  Serial.println(password);
}

void connectToMQTT() {
  /* Loop until connected to MQTT server */
  while (!mqtt.connected()) {
    Serial.print("Attempting MQTT connection...");

    boolean status = mqtt.connect(MAC_ID.c_str(), username, password);

    if (status == false) {
      Serial.println(" fail");
      Serial.print("failed, rc=");
      Serial.print(mqtt.state());
      Serial.println(" try again in 5 seconds");
      delay(5000);
    }

    else {

      Serial.println("Success");
      Serial.println("Topic to subscribe is : ");
      Serial.println(MAC_ID);
      mqtt.subscribe(MAC_ID.c_str());
      mqtt.subscribe("ESPPQM");
    }
  }
}

bool containsKey(const String &data) {
  for (auto &key : keys) {
    if (data.indexOf(key) >= 0) {  // just substring check
      Serial.print("Found key: ");
      Serial.println(key);
      return true;  // stop at first match
    }
  }
  return false;
}

void mqttCallback(char *topic, byte *payload, unsigned int len) {
  Serial.println();
  Serial.println("***************** Message arrived **************");
  Serial.println("Topic : " + String(topic));

  String command = "";
  for (int i = 0; i < len; i++) {
    command += (char)payload[i];
  }

  if (String(topic) == "meter/energy/clear" && command == "1") {
    node.setTransmitBuffer(0, 0x0000);
    node.setTransmitBuffer(1, 0x00F0);

    result = node.writeMultipleRegisters(0x000C, 2);

    if (result == node.ku8MBSuccess) {
      Serial.println("Energy clear command sent successfully");
    } else {
      Serial.print("Energy clear failed. Result = ");
      Serial.println(result);
    }
  }

  String message;
  for (int i = 0; i < len; i++) {
    message += (char)payload[i];
  }
  Serial.println("Message : " + message);

  if (securedMode) {
    message = initiateDecryption(message);
    Serial.println("Decrypted Message : " + message);
  }

  if (String(topic).equals("ESPPQM")) {
    if (!(message.equals("FETCH_GPS_COORDINATES") || message.equals("ENABLE_THRESHOLD_CHECK") || message.equals("DISABLE_THRESHOLD_CHECK") || message.equals("FETCH_METERS") || message.startsWith("METERS:") || containsKey(message))) {
      Serial.println("Message not allowed on topic : ESPPQM, ignoring.");
      return;  // stop processing
    }
  }

  if (message.equals("PUMPON")) {
    Serial0.println("RL2ON");
    Serial.println("RL2ON");
    delay(500);
    disableAutoRestart();
  } else if (message.equals("PUMPOFF")) {
    Serial0.println("RL2OFF");
    Serial.println("RL2OFF");
    delay(500);
    disableAutoRestart();
  } else if (message.equals("TIMEROFF")) {
    Serial0.println("RL1ON");
    Serial.println("RL1ON");
    delay(500);
  } else if (message.equals("TIMERON")) {
    Serial0.println("RL1OFF");
    Serial.println("RL1OFF");
    delay(500);
  } else if (message.equals("VERSION_CHECK")) {
    publishVerion();
  } else if (message.equals("FETCH_THRESHOLD_DATA")) {
    Serial.println("----- :: Reading EEPROM :: ----- ");
    initiateEEPROMread();
    Serial.println();
  } else if (message.equals("Status")) {
    publishStatus();
  } else if (message.equals("RESET_CONTROLLER")) {
    Serial.println("Restarting the MicroController...");
    ESP.restart();
  } else if (message.equals("ENABLE_THRESHOLD_CHECK")) {
    writeThresholdCheckStateIntoEEPROM(message);
  } else if (message.equals("DISABLE_THRESHOLD_CHECK")) {
    writeThresholdCheckStateIntoEEPROM(message);
  } else if (message.equals("FETCH_GPS_COORDINATES")) {
    publishGPSCoordinates();
  } else if (message.indexOf("getSDCardData:") != -1) {
    String date = message.substring(message.indexOf(":") + 1);
    date.trim();  // Removes \r \n spaces
    String path = "/CCMS/Log/" + date + ".txt";
    sendFileMQTT(SD, path.c_str());
  } else {
    parseData(message);
  }
  Serial.println("***********************************************");
}

void sendFileMQTT(fs::FS &fs, const char *path) {

  if (SD.cardType() == CARD_NONE) {
    Serial.println("❌ SD card not available. Trying to reinitialize.");
    if (!initSDCard()) return;
  }

  File file = fs.open(path);
  if (!file) {
    Serial.println("❌ Failed to open file");
    return;
  }

  // ⭐ GET TOTAL FILE SIZE
  size_t totalSize = file.size();
  Serial.printf("📦 File Size: %u bytes\n", totalSize);

  Serial.println("📄 Reading file in chunks...\n");

  char buffer[CHUNK_SIZE + 1];  // +1 for string termination
  int chunkNo = 0;

  unsigned long prevLoopMillis = 0;
  unsigned long currLoopMillis = 0;

  while (file.available()) {

    int len = file.readBytes(buffer, CHUNK_SIZE);
    buffer[len] = '\0';  // Make printable
    publishSDCardDataChunk(buffer, ++chunkNo);

    // Serial.printf("---- Chunk %d (%d bytes) ----\n", chunkNo, len);
    // Serial.println(buffer);
    Serial.println("----------------------------\n");
    currLoopMillis = millis();
    if (currLoopMillis - prevLoopMillis >= 500) {
      loopMQTT();
      prevLoopMillis = currLoopMillis;
    }

    delay(100);  // readability in Serial Monitor
  }

  file.close();
  Serial.println("✅ File read complete");
}

void publishSDCardDataChunk(const char *chunkData, int chunkNo) {
  StaticJsonDocument<2048> sd_chunk_doc;
  sd_chunk_doc["id"] = MAC_ID;
  sd_chunk_doc["info"] = "SD-Chunk";
  sd_chunk_doc["chunkNumber"] = chunkNo;
  sd_chunk_doc["chunkData"] = chunkData;
  sd_chunk_doc["deviceType"] = deviceTypes[deviceType];

  String chunk_Str;
  serializeJson(sd_chunk_doc, chunk_Str);
  // Serial.printf("Payload size before encryption: %u bytes\n", strlen(chunk_Str.c_str()));
  if (securedMode) {
    chunk_Str = initiateEncryption(chunk_Str);
    Serial.print("Encrypted Payload: ");
    Serial.println(chunk_Str);
  }
  // Serial.printf("Payload size after encryption: %u bytes\n", strlen(chunk_Str.c_str()));
  if (mqtt.connected()) {
    mqtt.publish("pqm", chunk_Str.c_str());
  }
}

void publishGPSCoordinates() {
  if (!getGPSLocation()) return;
  DynamicJsonDocument gps_doc(512);
  gps_doc["id"] = MAC_ID;
  gps_doc["info"] = "GPS Coordinates";
  gps_doc["latitude"] = latitude;
  gps_doc["longitude"] = longitude;
  gps_doc["deviceType"] = deviceTypes[deviceType];
  String gps_Str;
  serializeJson(gps_doc, gps_Str);
  if (securedMode) {
    gps_Str = initiateEncryption(gps_Str);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", gps_Str.c_str());
  }
}

void publishVerion() {
  DynamicJsonDocument ver_doc(512);
  ver_doc["id"] = MAC_ID;
  ver_doc["info"] = "Version";
  ver_doc["version"] = currentVersion;
  ver_doc["deviceType"] = deviceTypes[deviceType];
  String ver_Str;
  serializeJson(ver_doc, ver_Str);
  if (securedMode) {
    ver_Str = initiateEncryption(ver_Str);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", ver_Str.c_str());
  }
}

void publishStatus() {
  DynamicJsonDocument status_doc(512);
  status_doc["id"] = MAC_ID;
  status_doc["info"] = "Status";
  status_doc["status"] = "Active";
  status_doc["deviceType"] = deviceTypes[deviceType];
  String status_Str;
  serializeJson(status_doc, status_Str);
  if (securedMode) {
    status_Str = initiateEncryption(status_Str);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", status_Str.c_str());
  }
}

void writeThresholdCheckStateIntoEEPROM(String state) {
  if (state.equals("ENABLE_THRESHOLD_CHECK")) {
    writeEEPROM(400, 429, String(state));
  } else {
    writeEEPROM(400, 429, String(state));
  }
}

String getDoorState() {
  String currentDoorStatus = "Unknown";
  loopMQTT();
  Serial0.println("GETDATA");  //sending GETDATA command to MS51 controller
  delay(1000);
  readBuffer = Serial0.readStringUntil('\n');
  // Serial.println(readBuffer);
  DynamicJsonDocument door(512);
  DeserializationError error = deserializeJson(door, readBuffer);
  loopMQTT();
  if (error) {
    Serial.print("JSON parse error: ");
    Serial.println(error.c_str());
    return currentDoorStatus;
  }
  // Extract the value of DI1
  int di1 = door["DI1"];
  // Serial.print("DI1 = ");
  // Serial.println(di1);

  currentDoorStatus = di1 == 0 ? "Closed" : "Open";
  // currentDoorStatus = di1 == 0 ? "Open" : "Closed";

  if (!currentDoorStatus.equals(doorStatus)) {
    char *message = "";
    if (currentDoorStatus.equals("Open")) {
      message = "ALERT: The DOOR is OPEN.";
      publishDoorStatus();
    } else if (currentDoorStatus.equals("Closed")) {
      message = "NOTICE: The DOOR is CLOSED.";
    }
    // sendSMSUsingTinyGSM(message);
    doorStatus = currentDoorStatus;
  }
  loopMQTT();
  Serial.println("Door_Status : " + String(currentDoorStatus));
  return currentDoorStatus;
}

void publishDoorStatus() {
  DynamicJsonDocument door_doc(512);
  door_doc["id"] = MAC_ID;
  door_doc["info"] = "Door_Status";
  door_doc["status"] = "Open";
  door_doc["deviceType"] = deviceTypes[deviceType];
  String door_Str;
  serializeJson(door_doc, door_Str);
  if (securedMode) {
    door_Str = initiateEncryption(door_Str);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", door_Str.c_str());
  }
}

String getDateTime() {
  String dateAndTime = "Unknown";
  loopMQTT();
  if (modem.isNetworkConnected()) {
    String dateTime = modem.getGSMDateTime(DATE_FULL);
    // Parse the date and time from the full string
    // Format is typically "YYYY/MM/DD,HH:MM:SS+TZ"
    int commaIndex = dateTime.indexOf(',');
    if (commaIndex != -1) {
      String date = dateTime.substring(0, commaIndex);
      String time = dateTime.substring(commaIndex + 1, commaIndex + 9);  // Get HH:MM:SS

      Serial.print("Current Date and Time: ");
      Serial.print(date);
      Serial.print(" ");
      Serial.println(time);
      dateAndTime = date + " " + time;
    } else {
      Serial.println("Error parsing date and time");
    }
    // Serial.println("------------------------");
  } else {
    Serial.println("Network not connected - cannot get time");
  }
  loopMQTT();
  return dateAndTime;
}

// ------------------ GET RTC TIMESTAMP ------------------
String getRTCTimestamp() {
  DateTime now = rtc.now();

  char buffer[25];
  sprintf(buffer, "%04d/%02d/%02d %02d:%02d:%02d",
          now.year(),
          now.month(),
          now.day(),
          now.hour(),
          now.minute(),
          now.second());

  return String(buffer);
}

bool readParamFromMeter(uint16_t paramAddress, float &targetVar) {
  uint16_t answer = 0;
  uint16_t DATA1[10];
  answer = node.readHoldingRegisters(1, paramAddress, 6);
  if (answer == node.ku8MBSuccess) {
    for (int Aj = 0; Aj < 6; Aj++) {
      DATA1[Aj] = node.getResponseBuffer(Aj);
    }
    uint32_t combined = DATA1[1];
    combined = (combined << 16) | DATA1[0];
    memcpy(&targetVar, &combined, 4);
    delay(25);
    loopMQTT();
    return true;
  }
  loopMQTT();
  return false;
}

String getCurrentTime() {
  time_t currentEpoch = baseEpoch + ((millis() - baseMillis) / 1000);

  struct tm *t = localtime(&currentEpoch);

  char buffer[25];
  sprintf(buffer, "%04d-%02d-%02d %02d:%02d:%02d",
          t->tm_year + 1900,
          t->tm_mon + 1,
          t->tm_mday,
          t->tm_hour,
          t->tm_min,
          t->tm_sec);

  return String(buffer);
}

/*
void addJSY354RegisterData(JsonDocument &docu, uint16_t *allRegs, size_t count)
{
  JsonArray rawRegs = docu.createNestedArray("JSY354_REG_0100_027D");

  for (size_t i = 0; i < count; i++)
  {
    rawRegs.add(allRegs[i]);
  }
}
*/

void addJSY354MainValues(JsonDocument &docu, uint16_t *allRegs) {
  uint32_t totalActivePower = ((uint32_t)allRegs[9] << 16) | allRegs[10];
  uint32_t totalReactivePower = ((uint32_t)allRegs[14] << 16) | allRegs[15];
  uint32_t totalApparentPower = ((uint32_t)allRegs[20] << 16) | allRegs[19];

  uint32_t phaseAActiveEnergy = ((uint32_t)allRegs[26] << 16) | allRegs[27];
  uint32_t phaseBActiveEnergy = ((uint32_t)allRegs[28] << 16) | allRegs[29];
  uint32_t phaseCActiveEnergy = ((uint32_t)allRegs[30] << 16) | allRegs[31];
  uint32_t totalActiveEnergy = ((uint32_t)allRegs[32] << 16) | allRegs[33];

  uint32_t phaseAReactiveEnergy = ((uint32_t)allRegs[34] << 16) | allRegs[35];
  uint32_t phaseBReactiveEnergy = ((uint32_t)allRegs[36] << 16) | allRegs[37];
  uint32_t phaseCReactiveEnergy = ((uint32_t)allRegs[38] << 16) | allRegs[39];
  uint32_t totalReactiveEnergy = ((uint32_t)allRegs[40] << 16) | allRegs[41];

  uint32_t phaseAApparentEnergy = ((uint32_t)allRegs[42] << 16) | allRegs[43];
  uint32_t phaseBApparentEnergy = ((uint32_t)allRegs[44] << 16) | allRegs[45];
  uint32_t phaseCApparentEnergy = ((uint32_t)allRegs[46] << 16) | allRegs[47];
  uint32_t totalApparentEnergy = ((uint32_t)allRegs[48] << 16) | allRegs[49];

  uint32_t phaseAPositiveActiveEnergy = ((uint32_t)allRegs[52] << 16) | allRegs[53];
  uint32_t phaseBPositiveActiveEnergy = ((uint32_t)allRegs[54] << 16) | allRegs[55];
  uint32_t phaseCPositiveActiveEnergy = ((uint32_t)allRegs[56] << 16) | allRegs[57];
  uint32_t totalPositiveActiveEnergy = ((uint32_t)allRegs[58] << 16) | allRegs[59];

  uint32_t phaseAReverseActiveEnergy = ((uint32_t)allRegs[60] << 16) | allRegs[61];
  uint32_t phaseBReverseActiveEnergy = ((uint32_t)allRegs[62] << 16) | allRegs[63];
  uint32_t phaseCReverseActiveEnergy = ((uint32_t)allRegs[64] << 16) | allRegs[65];
  uint32_t totalReverseActiveEnergy = ((uint32_t)allRegs[66] << 16) | allRegs[67];

  uint32_t phaseAPositiveReactiveEnergy = ((uint32_t)allRegs[68] << 16) | allRegs[69];
  uint32_t phaseBPositiveReactiveEnergy = ((uint32_t)allRegs[70] << 16) | allRegs[71];
  uint32_t phaseCPositiveReactiveEnergy = ((uint32_t)allRegs[72] << 16) | allRegs[73];
  uint32_t totalPositiveReactiveEnergy = ((uint32_t)allRegs[74] << 16) | allRegs[75];

  uint32_t phaseAReverseReactiveEnergy = ((uint32_t)allRegs[76] << 16) | allRegs[77];
  uint32_t phaseBReverseReactiveEnergy = ((uint32_t)allRegs[78] << 16) | allRegs[79];
  uint32_t phaseCReverseReactiveEnergy = ((uint32_t)allRegs[80] << 16) | allRegs[81];
  uint32_t totalReverseReactiveEnergy = ((uint32_t)allRegs[82] << 16) | allRegs[83];

  VR_ = allRegs[0] / 100.0;
  VY_ = allRegs[1] / 100.0;
  VB_ = allRegs[2] / 100.0;
  IR_ = allRegs[3] / 100.0;
  IY_ = allRegs[4] / 100.0;
  IB_ = allRegs[5] / 100.0;
  WT_ = totalActivePower;
  VRY_ = allRegs[84] / 100.0;
  VYB_ = allRegs[85] / 100.0;
  VBR_ = allRegs[86] / 100.0;
  PF_ = allRegs[25] / 1000.0;
  FRQ_ = allRegs[21] / 100.0;
  VLNAVG_ = (VR_ + VY_ + VB_) / 3.0;
  VLLAVG_ = (VRY_ + VYB_ + VBR_) / 3.0;
  IAVG_ = (IR_ + IY_ + IB_) / 3.0;


  VHR_ = allRegs[96] / 100.0;
  VHY_ = allRegs[97] / 100.0;
  VHB_ = allRegs[98] / 100.0;
  IHR_ = allRegs[99] / 100.0;
  IHY_ = allRegs[100] / 100.0;
  IHB_ = allRegs[101] / 100.0;

  HarR3V_ = allRegs[258] / 100.0;
  HarY3V_ = allRegs[279] / 100.0;
  HarB3V_ = allRegs[300] / 100.0;
  HarR3I_ = allRegs[321] / 100.0;
  HarY3I_ = allRegs[342] / 100.0;
  HarB3I_ = allRegs[363] / 100.0;

  HarR5V_ = allRegs[260] / 100.0;
  HarY5V_ = allRegs[281] / 100.0;
  HarB5V_ = allRegs[302] / 100.0;
  HarR5I_ = allRegs[323] / 100.0;
  HarY5I_ = allRegs[344] / 100.0;
  HarB5I_ = allRegs[365] / 100.0;

  HarR7V_ = allRegs[262] / 100.0;
  HarY7V_ = allRegs[283] / 100.0;
  HarB7V_ = allRegs[304] / 100.0;
  HarR7I_ = allRegs[325] / 100.0;
  HarY7I_ = allRegs[346] / 100.0;
  HarB7I_ = allRegs[367] / 100.0;

  docu["VR"] = String(VR_, 2);
  docu["VY"] = String(VY_, 2);
  docu["VB"] = String(VB_, 2);
  docu["VRY"] = String(VRY_, 2);
  docu["VYB"] = String(VYB_, 2);
  docu["VBR"] = String(VBR_, 2);
  docu["IR"] = String(IR_, 2);
  docu["IY"] = String(IY_, 2);
  docu["IB"] = String(IB_, 2);
  docu["IAVG"] = String(IAVG_, 2);
  docu["VLN_AVG"] = String(VLNAVG_, 2);
  docu["VLL_AVG"] = String(VLLAVG_, 2);
  docu["WT"] = String(WT_, 2);
  docu["PF"] = String(fabs(PF_), 3);
  docu["FREQ"] = String(FRQ_, 2);

  docu["PF_R"] = String(fabs(allRegs[22] / 1000.0), 3);
  docu["PF_Y"] = String(fabs(allRegs[23] / 1000.0), 3);
  docu["PF_B"] = String(fabs(allRegs[24] / 1000.0), 3);
  docu["PF"] = String(fabs(allRegs[25] / 1000.0), 3);

  docu["WATTS_R"] = String(allRegs[6]);
  docu["WATTS_Y"] = String(allRegs[7]);
  docu["WATTS_B"] = String(allRegs[8]);
  docu["WT"] = String(totalActivePower);

  docu["VAR_R"] = String(allRegs[11]);
  docu["VAR_Y"] = String(allRegs[12]);
  docu["VAR_B"] = String(allRegs[13]);
  docu["VAR"] = String(totalReactivePower);

  docu["VA_R"] = String(allRegs[16]);
  docu["VA_Y"] = String(allRegs[17]);
  docu["VA_B"] = String(allRegs[18]);
  docu["VA_TOTAL"] = String(totalApparentPower);

  docu["KWHR"] = String(phaseAActiveEnergy / 100.0, 2);
  docu["KWHY"] = String(phaseBActiveEnergy / 100.0, 2);
  docu["KWHB"] = String(phaseCActiveEnergy / 100.0, 2);
  docu["KWH_TOTAL"] = String(totalActiveEnergy / 100.0, 2);

  docu["KVARH_R"] = String(phaseAReactiveEnergy / 100.0, 2);
  docu["KVARH_Y"] = String(phaseBReactiveEnergy / 100.0, 2);
  docu["KVARH_B"] = String(phaseCReactiveEnergy / 100.0, 2);
  docu["KVARH_TOTAL"] = String(totalReactiveEnergy / 100.0, 2);

  docu["KVAH_R"] = String(phaseAApparentEnergy / 100.0, 2);
  docu["KVAH_Y"] = String(phaseBApparentEnergy / 100.0, 2);
  docu["KVAH_B"] = String(phaseCApparentEnergy / 100.0, 2);
  docu["KVAH_TOTAL"] = String(totalApparentEnergy / 100.0, 2);

  docu["KWH_POS_R"] = String(phaseAPositiveActiveEnergy / 100.0, 2);
  docu["KWH_POS_Y"] = String(phaseBPositiveActiveEnergy / 100.0, 2);
  docu["KWH_POS_B"] = String(phaseCPositiveActiveEnergy / 100.0, 2);
  docu["KWH_POS_TOTAL"] = String(totalPositiveActiveEnergy / 100.0, 2);

  docu["KWH_REV_R"] = String(phaseAReverseActiveEnergy / 100.0, 2);
  docu["KWH_REV_Y"] = String(phaseBReverseActiveEnergy / 100.0, 2);
  docu["KWH_REV_B"] = String(phaseCReverseActiveEnergy / 100.0, 2);
  docu["KWH_REV_TOTAL"] = String(totalReverseActiveEnergy / 100.0, 2);

  docu["KVARH_POS_R"] = String(phaseAPositiveReactiveEnergy / 100.0, 2);
  docu["KVARH_POS_Y"] = String(phaseBPositiveReactiveEnergy / 100.0, 2);
  docu["KVARH_POS_B"] = String(phaseCPositiveReactiveEnergy / 100.0, 2);
  docu["KVARH_POS_TOTAL"] = String(totalPositiveReactiveEnergy / 100.0, 2);

  docu["KVARH_REV_R"] = String(phaseAReverseReactiveEnergy / 100.0, 2);
  docu["KVARH_REV_Y"] = String(phaseBReverseReactiveEnergy / 100.0, 2);
  docu["KVARH_REV_B"] = String(phaseCReverseReactiveEnergy / 100.0, 2);
  docu["KVARH_REV_TOTAL"] = String(totalReverseReactiveEnergy / 100.0, 2);

  docu["UAB"] = String(allRegs[84] / 100.0, 2);
  docu["UBC"] = String(allRegs[85] / 100.0, 2);
  docu["UCA"] = String(allRegs[86] / 100.0, 2);

  docu["UAB_ANGLE"] = String(allRegs[87] / 100.0, 2);
  docu["UBC_ANGLE"] = String(allRegs[88] / 100.0, 2);
  docu["UCA_ANGLE"] = String(allRegs[89] / 100.0, 2);
  docu["IAB_ANGLE"] = String(allRegs[90] / 100.0, 2);
  docu["IBC_ANGLE"] = String(allRegs[91] / 100.0, 2);
  docu["ICA_ANGLE"] = String(allRegs[92] / 100.0, 2);
  docu["UA_IA_ANGLE"] = String(allRegs[93] / 100.0, 2);
  docu["UB_IB_ANGLE"] = String(allRegs[94] / 100.0, 2);
  docu["UC_IC_ANGLE"] = String(allRegs[95] / 100.0, 2);

  docu["VHR"] = String(VHR_, 2);
  docu["VHY"] = String(VHY_, 2);
  docu["VHB"] = String(VHB_, 2);
  docu["IHR"] = String(IHR_, 2);
  docu["IHY"] = String(IHY_, 2);
  docu["IHB"] = String(IHB_, 2);
  /*["VTHD_R"] = String(VHR_, 2);
  docu["VTHD_Y"] = String(VHY_, 2);
  docu["VTHD_B"] = String(VHB_, 2);
  docu["ITHD_R"] = String(IHR_, 2);
  docu["ITHD_Y"] = String(IHY_, 2);
  docu["ITHD_B"] = String(IHB_, 2);*/
  docu["ALGEBRAIC_ACTIVE_ENERGY"] = String((((uint32_t)allRegs[102] << 16) | allRegs[103]) / 100.0, 2);
  docu["ALGEBRAIC_REACTIVE_ENERGY"] = String((((uint32_t)allRegs[104] << 16) | allRegs[105]) / 100.0, 2);
  docu["ALARM_STATUS"] = allRegs[51];
  docu["POWER_DIRECTION"] = allRegs[50];

  docu["HarR3V"] = String(HarR3V_, 2);
  docu["HarY3V"] = String(HarY3V_, 2);
  docu["HarB3V"] = String(HarB3V_, 2);
  docu["HarR3I"] = String(HarR3I_, 2);
  docu["HarY3I"] = String(HarY3I_, 2);
  docu["HarB3I"] = String(HarB3I_, 2);
  docu["HarR5V"] = String(HarR5V_, 2);
  docu["HarY5V"] = String(HarY5V_, 2);
  docu["HarB5V"] = String(HarB5V_, 2);
  docu["HarR5I"] = String(HarR5I_, 2);
  docu["HarY5I"] = String(HarY5I_, 2);
  docu["HarB5I"] = String(HarB5I_, 2);
  docu["HarR7V"] = String(HarR7V_, 2);
  docu["HarY7V"] = String(HarY7V_, 2);
  docu["HarB7V"] = String(HarB7V_, 2);
  docu["HarR7I"] = String(HarR7I_, 2);
  docu["HarY7I"] = String(HarY7I_, 2);
  docu["HarB7I"] = String(HarB7I_, 2);

  /*JsonArray rVoltageHarmonics = docu.createNestedArray("VOLTAGE_HARMONICS_R");
  JsonArray yVoltageHarmonics = docu.createNestedArray("VOLTAGE_HARMONICS_Y");
  JsonArray bVoltageHarmonics = docu.createNestedArray("VOLTAGE_HARMONICS_B");
  JsonArray rCurrentHarmonics = docu.createNestedArray("CURRENT_HARMONICS_R");
  JsonArray yCurrentHarmonics = docu.createNestedArray("CURRENT_HARMONICS_Y");
  JsonArray bCurrentHarmonics = docu.createNestedArray("CURRENT_HARMONICS_B");

  for (int i = 0; i < 21; i++)
  {
    rVoltageHarmonics.add(allRegs[256 + i] / 100.0);
    yVoltageHarmonics.add(allRegs[277 + i] / 100.0);
    bVoltageHarmonics.add(allRegs[298 + i] / 100.0);
    rCurrentHarmonics.add(allRegs[319 + i] / 100.0);
    yCurrentHarmonics.add(allRegs[340 + i] / 100.0);
    bCurrentHarmonics.add(allRegs[361 + i] / 100.0);
  }*/
}


// Read one JSY-MK-1039 and add it under its device name.
bool publishJSY1039Meter(uint8_t slaveId, const char *meterName, JsonDocument &group, int &devicesAdded) {
  uint8_t meterResult = node.readHoldingRegisters(slaveId, 0x0048, 9);
  if (meterResult != node.ku8MBSuccess) {
    Serial.print("JSY-MK-1039 read failed. Slave ID = ");
    Serial.print(slaveId);
    Serial.print(", result = ");
    Serial.println(meterResult);
    if (!group.containsKey("devices")) group.createNestedArray("devices");
    JsonObject failed = group["devices"].as<JsonArray>().createNestedObject();
    failed["slaveId"] = slaveId;
    failed["name"] = meterName;
    failed["deviceType"] = deviceTypeForSlave(slaveId);
    failed["errorType"] = "Modbus Error";
    failed["errorCode"] = String(meterResult);
    return false;
  }

  uint16_t voltageRaw = node.getResponseBuffer(0);
  int16_t currentRaw = (int16_t)node.getResponseBuffer(1);
  int16_t powerRaw = (int16_t)node.getResponseBuffer(2);
  uint32_t positiveEnergyRaw = ((uint32_t)node.getResponseBuffer(3) << 16) | node.getResponseBuffer(4);
  uint32_t negativeEnergyRaw = ((uint32_t)node.getResponseBuffer(5) << 16) | node.getResponseBuffer(6);
  uint16_t powerFactorRaw = node.getResponseBuffer(7);
  uint16_t frequencyRaw = node.getResponseBuffer(8);

  if (!group.containsKey("devices")) group.createNestedArray("devices");
  JsonObject meter = group["devices"].as<JsonArray>().createNestedObject();
  meter["slaveId"] = slaveId;
  meter["name"] = meterName;
  meter["deviceType"] = deviceTypeForSlave(slaveId);
  char reading[16];
  snprintf(reading, sizeof(reading), "%.2f", voltageRaw / 100.0);
  meter["V"] = reading;
  snprintf(reading, sizeof(reading), "%.2f", currentRaw / 100.0);
  meter["I"] = reading;
  snprintf(reading, sizeof(reading), "%.2f", powerRaw / 100.0);
  meter["WT"] = reading;
  snprintf(reading, sizeof(reading), "%.2f", positiveEnergyRaw / 100.0);
  meter["PE"] = reading;
  snprintf(reading, sizeof(reading), "%.2f", negativeEnergyRaw / 100.0);
  meter["NE"] = reading;
  snprintf(reading, sizeof(reading), "%.3f", powerFactorRaw / 1000.0);
  meter["PF"] = reading;
  snprintf(reading, sizeof(reading), "%.2f", frequencyRaw / 100.0);
  meter["FQ"] = reading;

  // Same shared limits as 3P: V→VR, I→IR, FQ→FRQ, PF→PF, WT→WATTS
  String checkThresholds = readEEPROM(400, 429);
  if (!checkThresholds.equals("DISABLE_THRESHOLD_CHECK")) {
    do {
      float VR_ = voltageRaw / 100.0;
      float IR_ = currentRaw / 100.0;
      float WT_ = powerRaw / 100.0;
      float PF_ = powerFactorRaw / 1000.0;
      float FRQ_ = frequencyRaw / 100.0;

      float VRL = preferences.getString("VRL").toFloat();
      float VRU = preferences.getString("VRU").toFloat();
      float VRLW = preferences.getString("VRLW").toFloat();
      float VRUW = preferences.getString("VRUW").toFloat();
      float IU = preferences.getString("IU").toFloat();
      float IUW = preferences.getString("IUW").toFloat();
      float PFL = preferences.getString("PFL").toFloat();
      float PFLW = preferences.getString("PFLW").toFloat();
      float FRQU = preferences.getString("FRQU").toFloat();
      float FRQL = preferences.getString("FRQL").toFloat();
      float FRQUW = preferences.getString("FRQUW").toFloat();
      float FRQLW = preferences.getString("FRQLW").toFloat();
      float WATTSU = preferences.getString("WATTSU").toFloat();
      float WATTSUW = preferences.getString("WATTSUW").toFloat();

      String jsonString;
      serializeJson(group, jsonString);
      const char *dt = globalDateTime.c_str();

      if (checkThresholdBreach(VR_, VRLW, VRUW, VRL, VRU, "VR", jsonString, dt, slaveId, meterName)) { };
      if (checkSingleThresholdBreach(IR_, IUW, IU, "IR", jsonString, dt, slaveId, meterName)) { };
      if (checkSingleLowerThresholdBreach(PF_, PFLW, PFL, "PF", jsonString, dt, slaveId, meterName)) { };
      if (checkThresholdBreach(FRQ_, FRQLW, FRQUW, FRQL, FRQU, "FRQ", jsonString, dt, slaveId, meterName)) { };
      if (checkSingleThresholdBreach(WT_, WATTSUW, WATTSU, "WATTS", jsonString, dt, slaveId, meterName)) { };
    } while (false);
  } else {
    Serial.println("Thresholds checking disabled.");
  }

  devicesAdded++;
  Serial.printf("%s slave %u added\n", meterName, slaveId);
  return true;
}

bool publishSinglePhaseReadings(JsonDocument &singlePhaseReadings) {
  int count = singlePhaseReadings["devices"].size();
  if (count == 0) {
    Serial.println("No meter readings to publish");
    return false;
  }
  singlePhaseReadings["numberOfDevices"] = count;
  return publishReadingChunk(singlePhaseReadings);
}

void readAndPublishParams() {

  // SINGLE DEVICE MODE
  if (singleDeviceMode) {
    unsigned long currentMillis = millis();
    readingsSamplingInterval = preferences.getString("SAMPRATE").toInt() * 1000;
    if (readingsSamplingInterval == 0) {
      readingsSamplingInterval = 1000;
    }
    if (currentMillis - previouslySampledMillis < readingsSamplingInterval) {
      return;
    }
    readingsPublishingInterval = preferences.getString("INTERVAL").toInt() * 1000;
    if (readingsPublishingInterval == 0) {
      readingsPublishingInterval = 1000;
    }
    bool publishDue = currentMillis - previouslyPublishedMillis >= readingsPublishingInterval;
    globalDateTime = getCurrentTime();

    // S,1 and S,2 = 1-phase meter. S,3 and S,4 = 3-phase meter.
    bool threePhase = (publishedDeviceTypeCode == "3" || publishedDeviceTypeCode == "4");

    if (threePhase) {
      DynamicJsonDocument group(256);
      int devicesAdded = 0;
      bool threePhasePublished = false;
      readOneConfigured354(currentMillis, publishDue, group, devicesAdded, threePhasePublished);
      if (publishDue && threePhasePublished) {
        previouslyPublishedMillis = currentMillis;
      }
    } else if (publishDue) {
      DynamicJsonDocument singlePhaseReadings(2048);
      int devicesAdded = 0;
      singlePhaseReadings["id"] = MAC_ID;
      singlePhaseReadings["info"] = "Readings";
      singlePhaseReadings["dateTime"] = globalDateTime;
      singlePhaseReadings["numberOfDevices"] = 1;
      singlePhaseReadings.createNestedArray("devices");
      clearBuffer();
      publishJSY1039Meter(1, "Device1", singlePhaseReadings, devicesAdded);
      if (singlePhaseReadings["devices"].size() > 0 && publishReadingChunk(singlePhaseReadings)) {
        previouslyPublishedMillis = currentMillis;
      }
    }

    previouslySampledMillis = currentMillis;
    return;
  }


  // MULTIPLE DEVICE MODE

  if (meterSetupCount == 0) {
    return;
  }

  unsigned long currentMillis = millis();
  readingsSamplingInterval = preferences.getString("SAMPRATE").toInt() * 1000;
  if (readingsSamplingInterval == 0) {
    readingsSamplingInterval = 1000;
  }
  if (currentMillis - previouslySampledMillis < readingsSamplingInterval) {
    return;
  }
  readingsPublishingInterval = preferences.getString("INTERVAL").toInt() * 1000;
  if (readingsPublishingInterval == 0) {
    readingsPublishingInterval = 1000;
  }
  bool publishDue = currentMillis - previouslyPublishedMillis >= readingsPublishingInterval;
  globalDateTime = getCurrentTime();

  // CREATE JSON GROUP
  DynamicJsonDocument singlePhaseReadings(16384);

  int devicesAdded = 0;
  bool threePhasePublished = false;

  singlePhaseReadings["id"] = MAC_ID;
  singlePhaseReadings["info"] = "Readings";
  singlePhaseReadings["dateTime"] = globalDateTime;
  singlePhaseReadings["numberOfDevices"] = 0;
  singlePhaseReadings.createNestedArray("devices");


  // FIRST PASS: JSY-MK-354
  // SECOND PASS: JSY-MK-1039

  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < meterSetupCount; i++) {
      MeterSetup &meter = meterSetups[i];
      bool threePhase = meter.model == 354;
      // Skip the meter if it does not belong to this pass
      if ((pass == 0 && !threePhase) ||(pass == 1 && threePhase)) {
        continue;
      }
      if (publishDue && !singleDeviceMode) {
        Serial.printf("Device %d (%s) slave %u is %s\n",
                      i + 1, meter.name, meter.slaveId, threePhase ? "3P" : "1P");
      }
      if (threePhase && publishDue) {
        active354Slave = meter.slaveId;
        deviceType = deviceTypeNameFromCode(meter.typeCode == 4 ? 4 : 3);
        readOneConfigured354(currentMillis,publishDue,singlePhaseReadings,devicesAdded,threePhasePublished);
      } else if (publishDue) {
        clearBuffer();
        publishJSY1039Meter(meter.slaveId,meter.name,singlePhaseReadings,devicesAdded
        );
      }
    }
  }


  // PUBLISH SINGLE-PHASE READINGS

  bool singlePhasePublished = false;
  if (publishDue && singlePhaseReadings["devices"].size() > 0) {
    singlePhasePublished = publishSinglePhaseReadings(singlePhaseReadings);
  }


  // UPDATE PUBLISHING TIME

  if (publishDue && (singlePhasePublished || threePhasePublished)) {
    previouslyPublishedMillis = currentMillis;
  }
  previouslySampledMillis = currentMillis;
}

void readOneConfigured354(unsigned long currentMillis, bool publishDue, JsonDocument &group, int &devicesAdded, bool &threePhasePublished) {

  bool publish = false;
  bool published = false;
  warningOccured = false;
  uint8_t result;

  readingsSamplingInterval = preferences.getString("SAMPRATE").toInt() * 1000;

  if (1) {

    DynamicJsonDocument docu(16384);
    docu["id"] = MAC_ID;
    docu["info"] = "Readings";
    String dateTime;
    // docu["dateTime"] = dateTime = globalDateTime = getDateTime();
    // docu["dateTime"] = dateTime = globalDateTime = getRTCTimestamp();
    docu["dateTime"] = dateTime = globalDateTime = getCurrentTime();
    Serial.println("Date time to publish is : ");
    Serial.println(dateTime.c_str());
    const char *dt = dateTime.c_str();
    // docu["Door_Status"] = getDoorState();
    // getDoorState();

    float VRL = preferences.getString("VRL").toFloat();
    float VRU = preferences.getString("VRU").toFloat();
    float VYL = preferences.getString("VYL").toFloat();
    float VYU = preferences.getString("VYU").toFloat();
    float VBL = preferences.getString("VBL").toFloat();
    float VBU = preferences.getString("VBU").toFloat();
    float VRYL = preferences.getString("VRYL").toFloat();
    float VRYU = preferences.getString("VRYU").toFloat();
    float VYBL = preferences.getString("VYBL").toFloat();
    float VYBU = preferences.getString("VYBU").toFloat();
    float VBRL = preferences.getString("VBRL").toFloat();
    float VBRU = preferences.getString("VBRU").toFloat();
    float WATTSL = preferences.getString("WATTSL").toFloat();
    float WATTSU = preferences.getString("WATTSU").toFloat();
    float IRU = preferences.getString("IRU").toFloat();
    float IYU = preferences.getString("IYU").toFloat();
    float IBU = preferences.getString("IBU").toFloat();

    float VRLW = preferences.getString("VRLW").toFloat();
    float VRUW = preferences.getString("VRUW").toFloat();
    float VYLW = preferences.getString("VYLW").toFloat();
    float VYUW = preferences.getString("VYUW").toFloat();
    float VBLW = preferences.getString("VBLW").toFloat();
    float VBUW = preferences.getString("VBUW").toFloat();
    float VRYLW = preferences.getString("VRYLW").toFloat();
    float VRYUW = preferences.getString("VRYUW").toFloat();
    float VYBLW = preferences.getString("VYBLW").toFloat();
    float VYBUW = preferences.getString("VYBUW").toFloat();
    float VBRLW = preferences.getString("VBRLW").toFloat();
    float VBRUW = preferences.getString("VBRUW").toFloat();
    float WATTSLW = preferences.getString("WATTSLW").toFloat();
    float WATTSUW = preferences.getString("WATTSUW").toFloat();
    float IRUW = preferences.getString("IRUW").toFloat();
    float IYUW = preferences.getString("IYUW").toFloat();
    float IBUW = preferences.getString("IBUW").toFloat();
    readingsPublishingInterval = preferences.getString("INTERVAL").toInt() * 1000;

    float V1PL = preferences.getString("V1PL").toFloat();
    float V1PU = preferences.getString("V1PU").toFloat();
    float V1PLW = preferences.getString("V1PLW").toFloat();
    float V1PUW = preferences.getString("V1PUW").toFloat();

    float V2PL = preferences.getString("V2PL").toFloat();
    float V2PU = preferences.getString("V2PU").toFloat();
    float V2PLW = preferences.getString("V2PLW").toFloat();
    float V2PUW = preferences.getString("V2PUW").toFloat();

    float IU = preferences.getString("IU").toFloat();
    float IUW = preferences.getString("IUW").toFloat();

    float PFL = preferences.getString("PFL").toFloat();
    float PFLW = preferences.getString("PFLW").toFloat();

    float FRQU = preferences.getString("FRQU").toFloat();
    float FRQL = preferences.getString("FRQL").toFloat();
    float FRQUW = preferences.getString("FRQUW").toFloat();
    float FRQLW = preferences.getString("FRQLW").toFloat();

    float VTHDU = preferences.getString("VTHDU").toFloat();
    float ITHDU = preferences.getString("ITHDU").toFloat();

    float VDPU = preferences.getString("VDPU").toFloat();
    float IDPU = preferences.getString("IDPU").toFloat();

    String checkThresholds = readEEPROM(400, 429);

    // Serial.print("Start -->");
    // getDateTime();

    // =========================================================
    // JSY-MK-1039 SINGLE-PHASE METER - MODBUS READ
    // Register 72 = Voltage
    // Register 73 = Current
    // Register 74 = Active Power
    // Registers 75-76 = Forward Energy
    // Registers 77-78 = Reverse Energy
    // Register 79 = Power Factor
    // Register 80 = Frequency
    // =========================================================

    clearBuffer();
    if (Serial.available()) {
      char command = Serial.read();

      if (command == '1') {
        node.setTransmitBuffer(0, 0x0000);
        node.setTransmitBuffer(1, 0x00F0);

        result = node.writeMultipleRegisters(0x000C, 2);

        if (result == node.ku8MBSuccess) {
          Serial.println("Energy clear command sent successfully");
        } else {
          Serial.print("Energy clear failed. Result = ");
          Serial.println(result);
        }
      }
    }



    // ============================================================
    //              JSY-MK-354 RAW VALUES
    // ============================================================

    // ------------------------------------------------------------
    // READ ALL REGISTERS 0100H - 027DH
    // ------------------------------------------------------------

    uint16_t allRegs[382] = { 0 };

    result = node.readHoldingRegisters(active354Slave, 0x0100, 64);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 64; i++)
        allRegs[i] = node.getResponseBuffer(i);
      if (deviceType.equals("3P-Basic")) {
        docu["VLL_AVG"] = String(VLLAVG_, 2);
        docu["VLN_AVG"] = String(VLNAVG_, 2);
        docu["IAVG"] = String(IAVG_, 2);

        float VDPR = getDeviationPercentage(VR_, VLNAVG_);
        float VDPY = getDeviationPercentage(VY_, VLNAVG_);
        float VDPB = getDeviationPercentage(VB_, VLNAVG_);
        docu["MAX_VDP_LN"] = String(getMaxDeviatedPercentage(VDPR, VDPY, VDPB));

        float VDPRY = getDeviationPercentage(VRY_, VLLAVG_);
        float VDPYB = getDeviationPercentage(VYB_, VLLAVG_);
        float VDPBR = getDeviationPercentage(VBR_, VLLAVG_);
        docu["MAX_VDP_LL"] = String(getMaxDeviatedPercentage(VDPRY, VDPYB, VDPBR));

        float IDPR = getDeviationPercentage(IR_, IAVG_);
        float IDPY = getDeviationPercentage(IY_, IAVG_);
        float IDPB = getDeviationPercentage(IB_, IAVG_);
        docu["MAX_VDP_I"] = String(getMaxDeviatedPercentage(IDPR, IDPY, IDPB));
      }


      if (deviceType.equals("3P-Adv")) {
        float VDPR = getDeviationPercentage(VR_, VLNAVG_);
        float VDPY = getDeviationPercentage(VY_, VLNAVG_);
        float VDPB = getDeviationPercentage(VB_, VLNAVG_);
        docu["MAX_VDP_LN"] = String(getMaxDeviatedPercentage(VDPR, VDPY, VDPB));

        float VDPRY = getDeviationPercentage(VRY_, VLLAVG_);
        float VDPYB = getDeviationPercentage(VYB_, VLLAVG_);
        float VDPBR = getDeviationPercentage(VBR_, VLLAVG_);
        docu["MAX_VDP_LL"] = String(getMaxDeviatedPercentage(VDPRY, VDPYB, VDPBR));

        float IDPR = getDeviationPercentage(IR_, IAVG_);
        float IDPY = getDeviationPercentage(IY_, IAVG_);
        float IDPB = getDeviationPercentage(IB_, IAVG_);
        docu["MAX_VDP_I"] = String(getMaxDeviatedPercentage(IDPR, IDPY, IDPB));

        docu["VLL_AVG"] = String(VLLAVG_, 2);
        docu["VLN_AVG"] = String(VLNAVG_, 2);
        docu["IAVG"] = String(IAVG_, 2);
      }

    } else {
      Serial.print("Modbus read failed. Slave ID = ");
      Serial.println(active354Slave);
      const char *meterName = meterNameForSlave(active354Slave);
      if (meterName[0] == '\0') meterName = "Device1";
      if (singleDeviceMode && publishDue) {
        DynamicJsonDocument failedReading(512);
        failedReading["id"] = MAC_ID;
        failedReading["info"] = "Readings";
        failedReading["dateTime"] = globalDateTime;
        failedReading["numberOfDevices"] = 1;
        JsonObject failed = failedReading.createNestedArray("devices").createNestedObject();
        failed["slaveId"] = active354Slave;
        failed["name"] = meterName;
        failed["deviceType"] = deviceTypeForSlave(active354Slave);
        failed["errorType"] = "Modbus Error";
        failed["errorCode"] = String(result);
        if (publishReadingChunk(failedReading)) threePhasePublished = true;
      } else if (!singleDeviceMode) {
        if (!group.containsKey("devices")) group.createNestedArray("devices");
        JsonObject failed = group["devices"].as<JsonArray>().createNestedObject();
        failed["slaveId"] = active354Slave;
        failed["name"] = meterName;
        failed["deviceType"] = deviceTypeForSlave(active354Slave);
        failed["errorType"] = "Modbus Error";
        failed["errorCode"] = String(result);
        devicesAdded++;
      }
      return;
    }

    result = node.readHoldingRegisters(active354Slave, 0x0140, 64);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 64; i++)
        allRegs[64 + i] = node.getResponseBuffer(i);
    }

    result = node.readHoldingRegisters(active354Slave, 0x0180, 64);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 64; i++)
        allRegs[128 + i] = node.getResponseBuffer(i);
    }

    result = node.readHoldingRegisters(active354Slave, 0x01C0, 64);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 64; i++)
        allRegs[192 + i] = node.getResponseBuffer(i);
    }

    result = node.readHoldingRegisters(active354Slave, 0x0200, 64);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 64; i++)
        allRegs[256 + i] = node.getResponseBuffer(i);
    }

    result = node.readHoldingRegisters(active354Slave, 0x0240, 62);

    if (result == node.ku8MBSuccess) {
      for (int i = 0; i < 62; i++)
        allRegs[320 + i] = node.getResponseBuffer(i);
    }

    // Existing JSY-MK-354 readings remain unchanged (Slave ID 1).
    addJSY354MainValues(docu, allRegs);

    docu["MAX_VDP_LN"] = String(getMaxDeviatedPercentage(
      getDeviationPercentage(VR_, VLNAVG_),
      getDeviationPercentage(VY_, VLNAVG_),
      getDeviationPercentage(VB_, VLNAVG_)));
    docu["MAX_VDP_LL"] = String(getMaxDeviatedPercentage(
      getDeviationPercentage(VRY_, VLLAVG_),
      getDeviationPercentage(VYB_, VLLAVG_),
      getDeviationPercentage(VBR_, VLLAVG_)));
    docu["MAX_VDP_I"] = String(getMaxDeviatedPercentage(
      getDeviationPercentage(IR_, IAVG_),
      getDeviationPercentage(IY_, IAVG_),
      getDeviationPercentage(IB_, IAVG_)));


    //addJSY354RegisterData(docu, allRegs, 382);


    docu["deviceType"] = deviceTypes[deviceType];

    String jsonString;
    serializeJson(docu, jsonString);

    // Serial.print("End -->");
    // getDateTime();

    // IAVG_ = 100.00;

    // VR_ = 230.00;
    // VY_ = 230.00;
    // VB_ = 230.00;
    // VRY_ = 230.00;
    // VYB_ = 230.00;
    // VBR_ = 230.00;
    // WT_ = 4000.00;
    // IR_ = 80.00;
    // IY_ = 80.00;
    // IB_ = 80.00;

    // if (IAVG_ > 0) {
    if (publishDue && (deviceType.equals("3P-Adv") || deviceType.equals("3P-Basic"))) {
      const char *meterName = meterNameForSlave(active354Slave);
      if (meterName[0] == '\0') meterName = "Device1";
      docu["slaveId"] = active354Slave;
      docu["name"] = meterName;
      if (singleDeviceMode) {
        if (publish354Reading(docu, group)) threePhasePublished = true;
      } else {
        add354ToDevices(docu, group);
        devicesAdded++;
      }
      published = true;
      publishedReadingsOnce = false;
    }
    // } else {
    //   if (!publishedReadingsOnce) {
    //     Serial.print("Data to be published once after Turning OFF Motor: ");
    //     Serial.println(jsonString);
    //     if(securedMode){
    //       jsonString = initiateEncryption(jsonString);
    //     }
    //     mqtt.publish("pqm", jsonString.c_str());
    //     Serial.println("Done.");
    //     publishedReadingsOnce = true;
    //   }
    // }

    // storeReadingsIntoSDCard(jsonString);
    // storeDataIntoparticularDatedSdCardFile(dt, jsonString);

    previouslySampledMillis = currentMillis;

    const char *breachMeterName = meterNameForSlave(active354Slave);
    if (breachMeterName[0] == '\0') breachMeterName = "Device1";

    if (!checkThresholds.equals("DISABLE_THRESHOLD_CHECK")) {
      // if (IAVG_ > 0) {
      do {
        if (deviceType.equals("3P-Adv") || deviceType.equals("3P-Basic")) {
          if (checkThresholdBreach(VR_, V1PLW, V1PUW, V1PL, V1PU, "VR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(VY_, V1PLW, V1PUW, V1PL, V1PU, "VY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(VB_, V1PLW, V1PUW, V1PL, V1PU, "VB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(VRY_, V2PLW, V2PUW, V2PL, V2PU, "VRY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(VYB_, V2PLW, V2PUW, V2PL, V2PU, "VYB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(VBR_, V2PLW, V2PUW, V2PL, V2PU, "VBR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };

          if (checkSingleThresholdBreach(IR_, IUW, IU, "IR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleThresholdBreach(IY_, IUW, IU, "IY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleThresholdBreach(IB_, IUW, IU, "IB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          // if (checkSingleThresholdBreach(IR_, IRUW, IRU, "IR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          // if (checkSingleThresholdBreach(IY_, IYUW, IYU, "IY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          // if (checkSingleThresholdBreach(IB_, IBUW, IBU, "IB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };

          if (checkSingleLowerThresholdBreach(PF_, PFLW, PFL, "PF", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(FRQ_, FRQLW, FRQUW, FRQL, FRQU, "FRQ", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };

          if (checkSingleUpperCriticalThresholdBreach(VHR_, VTHDU, "VHR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleUpperCriticalThresholdBreach(VHY_, VTHDU, "VHY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleUpperCriticalThresholdBreach(VHB_, VTHDU, "VHB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };

          if (checkSingleUpperCriticalThresholdBreach(IHR_, ITHDU, "IHR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleUpperCriticalThresholdBreach(IHY_, ITHDU, "IHY", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleUpperCriticalThresholdBreach(IHB_, ITHDU, "IHB", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };

          // checkThresholdBreach(WT_, WATTSLW, WATTSUW, WATTSL, WATTSU, "WATTS", jsonString);
          // if (checkThresholdBreach(WT_, WATTSLW, WATTSUW, WATTSL, WATTSU, "WATTS")) { publish = true; };

          if (checkSingleThresholdBreach(WT_, WATTSUW, WATTSU, "WATTS", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
        }
        if (deviceType.equals("1P-Basic")) {
          if (checkThresholdBreach(VR_, V1PLW, V1PUW, V1PL, V1PU, "VR1", jsonString, dt, active354Slave, breachMeterName)) { publish = true; }
          if (checkSingleThresholdBreach(IR_, IUW, IU, "IR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          // if (checkSingleUpperCriticalThresholdBreach(VHR_, VTHDU, "VHR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          // if (checkSingleUpperCriticalThresholdBreach(IHR_, ITHDU, "IHR", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleLowerThresholdBreach(PF_, PFLW, PFL, "PF", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkThresholdBreach(FRQ_, FRQLW, FRQUW, FRQL, FRQU, "FRQ", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
          if (checkSingleThresholdBreach(WT_, WATTSUW, WATTSU, "WATTS", jsonString, dt, active354Slave, breachMeterName)) { publish = true; };
        }

        // } else {
        //   Serial.println("Current passing is Zero.");
        // }
      } while (false);
    } else {
      Serial.println("Thresholds checking disabled.");
    }

    if (warningOccured == true) {
      publish = true;
    }

    // VRY_ = 20.00;
    // IR_ = 20.00;

    // checkVoltageDeviation(VR_, VLNAVG_, "Voltage Imbalance - VR", jsonString, dt, 7);
    // checkVoltageDeviation(VY_, VLNAVG_, "Voltage Imbalance - VY", jsonString, dt, 7);
    // checkVoltageDeviation(VB_, VLNAVG_, "Voltage Imbalance - VB", jsonString, dt, 7);
    // checkVoltageDeviation(VRY_, VLLAVG_, "Voltage Imbalance - VRY", jsonString, dt, 7);
    // checkVoltageDeviation(VYB_, VLLAVG_, "Voltage Imbalance - VYB", jsonString, dt, 7);
    // checkVoltageDeviation(VBR_, VLLAVG_, "Voltage Imbalance - VBR", jsonString, dt, 7);
    // checkCurrentDeviation(IR_, IAVG_, "Current Imbalance - IR", jsonString, dt, 8);
    // checkCurrentDeviation(IY_, IAVG_, "Current Imbalance - IY", jsonString, dt, 8);
    // checkCurrentDeviation(IB_, IAVG_, "Current Imbalance - IB", jsonString, dt, 8);

    float vrd = getDeviationPercentage(VR_, VLNAVG_);
    float vyd = getDeviationPercentage(VY_, VLNAVG_);
    float vbd = getDeviationPercentage(VB_, VLNAVG_);

    // vrd = -10.21;
    // vyd = 5.20;
    // vbd = 5.19;
    if (deviceType.equals("3P-Adv") || deviceType.equals("3P-Basic")) {
      if (getMaxDeviatedPhaseAndInitiatePublishDeviation(vrd, vyd, vbd,
                                                         "Voltage Imbalance",
                                                         "Voltage Imbalance",
                                                         "Voltage Imbalance",
                                                         VR_, VY_, VB_,
                                                         VLNAVG_, jsonString,
                                                         dt, VDPU, 7)) { publish = true; };

      float vryd = getDeviationPercentage(VRY_, VLLAVG_);
      float vybd = getDeviationPercentage(VYB_, VLLAVG_);
      float vbrd = getDeviationPercentage(VBR_, VLLAVG_);

      // vryd = 5.21;
      // vybd = 5.20;
      // vbrd = 5.19;
      if (getMaxDeviatedPhaseAndInitiatePublishDeviation(vryd, vybd, vbrd,
                                                         "Voltage Imbalance",
                                                         "Voltage Imbalance",
                                                         "Voltage Imbalance",
                                                         VRY_, VYB_, VBR_,
                                                         VLLAVG_, jsonString,
                                                         dt, VDPU, 7)) { publish = true; };

      float ird = getDeviationPercentage(IR_, IAVG_);
      float iyd = getDeviationPercentage(IY_, IAVG_);
      float ibd = getDeviationPercentage(IB_, IAVG_);

      // ird = 10.21;
      // iyd = 10.20;
      // ibd = 10.19;
      if (getMaxDeviatedPhaseAndInitiatePublishDeviation(ird, iyd, ibd,
                                                         "Current Imbalance",
                                                         "Current Imbalance",
                                                         "Current Imbalance",
                                                         IR_, IY_, IB_,
                                                         IAVG_, jsonString,
                                                         dt, IDPU, 8)) { publish = true; };
    }

    /* if (publish == true &&
    published == false &&
    (currentMillis - previouslyPublishedMillis >= readingsPublishingInterval)) {
      if (mqtt.connected()) {

        /* Publish the data 
        if (deviceType.equals("1P-Basic") || deviceType.equals("3P-Basic")) {
          String readingsData = String(jsonString);
          Serial.print("Data to be published: ");
          Serial.println(readingsData);
          if (securedMode) {
            readingsData = initiateEncryption(readingsData);
          }
          if (mqtt.publish("pqm", readingsData.c_str())) {
            Serial.println("Done.");
            // Serial.println(++count);
            // previouslyPublishedMillis = currentMillis;
            // publishedReadingsOnce = false;
          } else {
            Serial.println("Data publish failed: ");
            Serial.print("MQTT state after publish = ");
            Serial.println(mqtt.state());
          }
        } else if (deviceType.equals("3P-Adv")) {
          if (publish3PAdvChunks(jsonString)) {
            Serial.println("All chunks publishing done.");
            // Serial.println(++count);
            // previouslyPublishedMillis = currentMillis;
            // publishedReadingsOnce = false;
          } else {
            Serial.println("Data publish failed: ");
          }
        }

      } else {
        Serial.println("MQTT not connected, can't publish Readings.");
      }
    }*/

    if (publish == true && published == false) {

      if (!breachDataPublishedOnce || currentMillis - lastBreachDataPublishMillis >= breachDataPublishInterval) {

        if (mqtt.connected()) {

          if (deviceType.equals("1P-Basic") || deviceType.equals("3P-Basic")) {

            String readingsData = String(jsonString);

            if (securedMode) {
              readingsData = initiateEncryption(readingsData);
            }

            if (mqtt.publish("pqm", readingsData.c_str())) {
              Serial.println("Breach data published.");
              lastBreachDataPublishMillis = currentMillis;
              breachDataPublishedOnce = true;
            }

          } else if (deviceType.equals("3P-Adv")) {

            if (publish3PAdvChunks(jsonString)) {
              Serial.println("Breach data published.");
              lastBreachDataPublishMillis = currentMillis;
              breachDataPublishedOnce = true;
            }
          }
        }
      }
    }
    if (publish == false) {
      breachDataPublishedOnce = false;
    }
    //Serial.println("*****************************************************************");
  } else {
    delay(50);
  }
}

bool publish3PAdvChunks(const String &fullJson) {
  DynamicJsonDocument src(16384);

  if (deserializeJson(src, fullJson)) {
    Serial.println("Failed to parse JSY-MK-354 JSON");
    return false;
  }

  // JSY-MK-354: publish only the requested parameters in two chunks.
  for (int chunkNo = 1; chunkNo <= 2; chunkNo++) {
    if (!publishChunk(src, chunkNo)) {
      Serial.printf("JSY-MK-354 chunk %d failed; stopping this meter.\n", chunkNo);
      return false;
    }
  }
  return true;
}

bool publishReadingChunk(JsonDocument &chunk) {
  String payload;
  serializeJson(chunk, payload);
  int chunkNo = chunk["chunkNo"].as<int>();
  int totalChunks = chunk["totalChunks"].as<int>();
  if (chunkNo > 0 && totalChunks > 0) {
    Serial.printf("Chunk %d/%d: ", chunkNo, totalChunks);
  } else {
    Serial.print("Data to be published: ");
  }
  Serial.println(payload);
  Serial.printf("Readings size=%u\n", (unsigned)payload.length());
  loopMQTT();
  if (securedMode) payload = initiateEncryption(payload);
  if (!mqtt.connected()) {
    Serial.println("MQTT disconnected before chunk publish; attempting reconnect.");
    connectToMQTT();
  }
  delay(150);
  if (mqtt.publish("pqm", payload.c_str())) {
    Serial.println("Readings: Done");
    return true;
  }
  Serial.printf("Chunk %d publish failed. MQTT state=%d, connected=%d, payload=%u bytes\n",
                chunkNo, mqtt.state(), mqtt.connected(), (unsigned)payload.length());
  return false;
}

void copy354Fields(JsonObject meter, JsonDocument &src) {
  const char *keys[] = {
    "VR", "VY", "VB", "VRY", "VYB", "VBR", "IR", "IY", "IB",
    "MAX_VDP_LN", "MAX_VDP_LL", "MAX_VDP_I", "VLN_AVG", "VLL_AVG", "IAVG",
    "PF", "FREQ", "WT", "VAR", "VA_TOTAL",
    "KWHR", "KWHY", "KWHB", "KWH_TOTAL",
    "VHR", "VHY", "VHB", "IHR", "IHY", "IHB",
    "HarR3V", "HarY3V", "HarB3V", "HarR3I", "HarY3I", "HarB3I",
    "HarR5V", "HarY5V", "HarB5V", "HarR5I", "HarY5I", "HarB5I",
    "HarR7V", "HarY7V", "HarB7V", "HarR7I", "HarY7I", "HarB7I"
  };
  for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
    meter[keys[i]] = src[keys[i]];
  }
}

void add354ToDevices(JsonDocument &src, JsonDocument &group) {
  if (!group.containsKey("devices")) group.createNestedArray("devices");
  JsonObject meter = group["devices"].as<JsonArray>().createNestedObject();
  meter["slaveId"] = src["slaveId"];
  meter["name"] = src["name"];
  meter["deviceType"] = deviceTypeForSlave(src["slaveId"].as<uint8_t>());
  copy354Fields(meter, src);
}

bool publish354Reading(JsonDocument &src, JsonDocument &singlePhase) {
  (void)singlePhase;
  DynamicJsonDocument chunk(16384);
  chunk["id"] = src["id"];
  chunk["info"] = "Readings";
  chunk["dateTime"] = src["dateTime"];
  chunk["numberOfDevices"] = 1;
  JsonObject meter = chunk.createNestedArray("devices").createNestedObject();
  meter["slaveId"] = src["slaveId"];
  meter["name"] = src["name"];
  meter["deviceType"] = deviceTypeForSlave(src["slaveId"].as<uint8_t>());
  copy354Fields(meter, src);
  return publishReadingChunk(chunk);
}

bool publishChunk(JsonDocument &src, int chunkNo) {
  DynamicJsonDocument chunk(4096);

  chunk["id"] = src["id"];
  chunk["info"] = src["info"];
  chunk["dateTime"] = src["dateTime"];
  chunk["deviceType"] = src["deviceType"];
  chunk["slaveId"] = src["slaveId"];
  chunk["name"] = src["name"];
  chunk["chunkNo"] = chunkNo;
  chunk["totalChunks"] = 2;

  switch (chunkNo) {
    case 1:
      chunk["VR"] = src["VR"];
      chunk["VY"] = src["VY"];
      chunk["VB"] = src["VB"];

      chunk["VRY"] = src["VRY"];
      chunk["VYB"] = src["VYB"];
      chunk["VBR"] = src["VBR"];

      chunk["IR"] = src["IR"];
      chunk["IY"] = src["IY"];
      chunk["IB"] = src["IB"];

      chunk["MAX_VDP_LN"] = src["MAX_VDP_LN"];
      chunk["MAX_VDP_LL"] = src["MAX_VDP_LL"];
      chunk["MAX_VDP_I"] = src["MAX_VDP_I"];

      chunk["VLN_AVG"] = src["VLN_AVG"];
      chunk["VLL_AVG"] = src["VLL_AVG"];
      chunk["IAVG"] = src["IAVG"];

      chunk["PF"] = src["PF"];
      chunk["FREQ"] = src["FREQ"];
      chunk["WT"] = src["WT"];
      chunk["VAR"] = src["VAR"];
      chunk["VA_TOTAL"] = src["VA_TOTAL"];
      break;

    case 2:
      chunk["KWHR"] = src["KWHR"];
      chunk["KWHY"] = src["KWHY"];
      chunk["KWHB"] = src["KWHB"];
      chunk["KWH_TOTAL"] = src["KWH_TOTAL"];

      chunk["VHR"] = src["VHR"];
      chunk["VHY"] = src["VHY"];
      chunk["VHB"] = src["VHB"];
      chunk["IHR"] = src["IHR"];
      chunk["IHY"] = src["IHY"];
      chunk["IHB"] = src["IHB"];

      chunk["HarR3V"] = src["HarR3V"];
      chunk["HarY3V"] = src["HarY3V"];
      chunk["HarB3V"] = src["HarB3V"];
      chunk["HarR3I"] = src["HarR3I"];
      chunk["HarY3I"] = src["HarY3I"];
      chunk["HarB3I"] = src["HarB3I"];

      chunk["HarR5V"] = src["HarR5V"];
      chunk["HarY5V"] = src["HarY5V"];
      chunk["HarB5V"] = src["HarB5V"];
      chunk["HarR5I"] = src["HarR5I"];
      chunk["HarY5I"] = src["HarY5I"];
      chunk["HarB5I"] = src["HarB5I"];

      chunk["HarR7V"] = src["HarR7V"];
      chunk["HarY7V"] = src["HarY7V"];
      chunk["HarB7V"] = src["HarB7V"];
      chunk["HarR7I"] = src["HarR7I"];
      chunk["HarY7I"] = src["HarY7I"];
      chunk["HarB7I"] = src["HarB7I"];
      break;

    default:
      Serial.printf("Invalid JSY-MK-354 chunk number: %d\n", chunkNo);
      return false;
  }

  String payload;
  serializeJson(chunk, payload);
  Serial.printf("JSY-MK-354 Chunk %d Data to be published: ", chunkNo);
  Serial.println(payload);

  Serial.printf("JSY-MK-354 Chunk %d size=%u\n", chunkNo, (unsigned)payload.length());
  loopMQTT();
  if (securedMode) {
    payload = initiateEncryption(payload);
  }
  if (!mqtt.connected()) {
    Serial.println("MQTT disconnected before JSY-MK-354 chunk publish; attempting reconnect.");
    connectToMQTT();
  }
  delay(150);
  if (mqtt.publish("pqm", payload.c_str())) {
    Serial.printf("JSY-MK-354 Chunk %d: Done\n", chunkNo);
    return true;
  }

  Serial.printf("JSY-MK-354 Chunk %d publish failed. MQTT state=%d, connected=%d, payload=%u bytes\n",
                chunkNo, mqtt.state(), mqtt.connected(), (unsigned)payload.length());
  return false;
}

void checkVoltageDeviation(float reading, float average, String readingName, String readings, const char *dt, int eventId) {

  if (average == 0.0) {
    Serial.println("Average is zero, can't calculate deviation percentage");
    return;
  }

  // Serial.printf("Reading of %s phase is %.2f\n", readingName.c_str(), reading);
  // Serial.printf("Average of %s phase is %.2f\n", readingName.c_str(), average);

  float deviation = average - reading;
  // Serial.printf("Deviation of %s phase is %.2f\n", readingName.c_str(), deviation);

  float deviationPercentage = (deviation / average) * 100.0;
  // Serial.printf("Percentage deviation of %s phase is %.2f%%\n", readingName.c_str(), deviationPercentage);

  if (deviationPercentage > 3) {
    // if (true) {
    publishDeviation(String(reading), String(readingName), "Critical", String(average), String(deviationPercentage), readings, dt, eventId);
  }
}

void checkCurrentDeviation(float reading, float average, String readingName, String readings, const char *dt, int eventId) {

  if (average == 0.0) {
    Serial.println("Average is zero, can't calculate deviation percentage");
    return;
  }

  // Serial.printf("Reading of %s phase is %.2f\n", readingName.c_str(), reading);
  // Serial.printf("Average of %s phase is %.2f\n", readingName.c_str(), average);

  float deviation = average - reading;
  // Serial.printf("Deviation of %s phase is %.2f\n", readingName.c_str(), deviation);

  float deviationPercentage = (deviation / average) * 100.0;
  // Serial.printf("Percentage deviation of %s phase is %.2f%%\n", readingName.c_str(), deviationPercentage);

  if (deviationPercentage > 20) {
    // if (true) {
    publishDeviation(String(reading), String(readingName), "Critical", String(average), String(deviationPercentage), readings, dt, eventId);
  }
}

float getDeviationPercentage(float reading, float average) {

  if (average == 0.0) {
    // Serial.println("Average is zero, so deviation percentage is 0.0");
    return 0.0;
  }

  float deviation = average - reading;
  float deviationPercentage = (deviation / average) * 100.0;
  return deviationPercentage;
}

float getMaxDeviatedPercentage(float percentage1, float percentage2, float percentage3) {

  float maxDev = max(percentage1, max(percentage2, percentage3));

  bool p1Max = abs(percentage1 - maxDev) < EPSILON;
  bool p2Max = abs(percentage2 - maxDev) < EPSILON;
  bool p3Max = abs(percentage3 - maxDev) < EPSILON;

  if (abs(percentage1 - maxDev) < EPSILON) {
    return percentage1;
  } else if (abs(percentage2 - maxDev) < EPSILON) {
    return percentage2;
  } else {
    return percentage3;
  }
}

bool getMaxDeviatedPhaseAndInitiatePublishDeviation(
  float percentage1, float percentage2, float percentage3,
  String paramName1, String paramName2, String paramName3,
  float value1, float value2, float value3,
  float average,
  String readings,
  const char *dt,
  float percentageLimit,
  int eventId) {

  bool deviated = false;

  float maxDev = max(percentage1, max(percentage2, percentage3));

  bool p1Max = abs(percentage1 - maxDev) < EPSILON;
  bool p2Max = abs(percentage2 - maxDev) < EPSILON;
  bool p3Max = abs(percentage3 - maxDev) < EPSILON;

  float readValue;
  String paramDeviated;
  float percentage;

  if (abs(percentage1 - maxDev) < EPSILON) {
    readValue = value1;
    paramDeviated = paramName1;
    percentage = percentage1;
  } else if (abs(percentage2 - maxDev) < EPSILON) {
    readValue = value2;
    paramDeviated = paramName2;
    percentage = percentage2;
  } else {
    readValue = value3;
    paramDeviated = paramName3;
    percentage = percentage3;
  }

  if (percentage > percentageLimit) {
    publishDeviation(String(readValue), paramDeviated, "Critical", String(average), String(percentage), readings, dt, eventId);
    deviated = true;
  }

  return deviated;
}

void publishDeviation(String readValue, String paramDeviated, String severity, String average, String percentage, String readings, const char *dt, int eventId) {
  DynamicJsonDocument doc(1024);
  doc["id"] = MAC_ID;
  doc["info"] = "Deviation detected";
  doc["severity"] = severity;
  doc["parameter"] = paramDeviated;
  doc["readingFromMeter"] = readValue;
  doc["averageFromMeter"] = average;
  doc["deviationPercentage"] = percentage;
  doc["eventId"] = String(eventId);
  doc["deviceType"] = deviceTypes[deviceType];
  String deviation_doc;
  serializeJson(doc, deviation_doc);
  // storeDataIntoparticularDatedSdCardFile(dt, deviation_doc);
  if (securedMode) {
    deviation_doc = initiateEncryption(deviation_doc);
    readings = initiateEncryption(readings);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", deviation_doc.c_str());
    // Serial.println(++count);
    // mqtt.publish("pqm", readings.c_str());
  }
}

template<typename T>
void serialLog(T value) {
  Serial.println(value);

  static String varMemoryAllocatedOnce;
  varMemoryAllocatedOnce = "";
  varMemoryAllocatedOnce += value;

  // storeLog(varMemoryAllocatedOnce);
}

void storeLog(String data) {
  const char *dt = globalDateTime.c_str();
  storeDataIntoparticularDatedSdCardFile(dt, data);
}

void storeDataIntoparticularDatedSdCardFile(const char *dt, String jsonString) {

  getFileNameFromDateTime(dt, myFilePath, sizeof(myFilePath));

  if (safeAppendFile(SD, myFilePath, jsonString.c_str())) {
  } else {
    // If write failed, try to reinitialize SD card
    if (!initSDCard()) {
      Serial.println("Failed to reinitialize SD card");
    }
  }
}

String getONTime(uint32_t totalSeconds) {
  uint32_t hours = totalSeconds / 3600;
  uint32_t minutes = (totalSeconds % 3600) / 60;
  uint32_t seconds = totalSeconds % 60;

  String h = String(hours);
  String m = (minutes < 10 ? "0" : "") + String(minutes);
  String s = (seconds < 10 ? "0" : "") + String(seconds);

  return h + ":" + m + ":" + s;
}

float getFloatFromBuffer(uint8_t index) {
  uint16_t lo = node.getResponseBuffer(index);
  uint16_t hi = node.getResponseBuffer(index + 1);

  uint32_t raw = ((uint32_t)hi << 16) | lo;
  float val;
  memcpy(&val, &raw, sizeof(float));
  return val;
}

uint32_t getLongInverseFromBuffer(uint8_t index) {
  uint16_t hi = node.getResponseBuffer(index);
  uint16_t lo = node.getResponseBuffer(index + 1);

  return ((uint32_t)hi << 16) | lo;
}

void clearBuffer() {
  delay(25);
  node.clearResponseBuffer();
}

void storeReadingsIntoSDCard(String jsonString) {
  if (safeAppendFile(SD, filePath, jsonString.c_str())) {
    // Read the file again
    // readFile(SD, filePath);
  } else {
    // If write failed, try to reinitialize SD card
    if (!initSDCard()) {
      Serial.println("Failed to reinitialize SD card");
    }
  }
}

struct BreachAlertSlot {
  char key[32];
  unsigned long lastMillis;
  bool used;
};

BreachAlertSlot breachAlertSlots[48];

// Each parameter is timed on its own. A high breach and a low breach of the
// same parameter are separate. The first time it is outside the limit it is
// published. The same breach is not published again until 2 minutes have passed.
bool breachAlertDue(const String &phase, const char *side, uint8_t slaveId) {
  char key[32];
  snprintf(key, sizeof(key), "%u_%s_%s", slaveId, phase.c_str(), side);
  unsigned long now = millis();
  int freeSlot = -1;

  for (int i = 0; i < 48; i++) {
    if (!breachAlertSlots[i].used) {
      if (freeSlot < 0) freeSlot = i;
      continue;
    }
    if (strcmp(breachAlertSlots[i].key, key) == 0) {
      if (now - breachAlertSlots[i].lastMillis < breachDataPublishInterval) {
        return false;
      }
      breachAlertSlots[i].lastMillis = now;
      return true;
    }
  }

  if (freeSlot < 0) freeSlot = 0;
  strncpy(breachAlertSlots[freeSlot].key, key, sizeof(breachAlertSlots[freeSlot].key) - 1);
  breachAlertSlots[freeSlot].key[sizeof(breachAlertSlots[freeSlot].key) - 1] = '\0';
  breachAlertSlots[freeSlot].lastMillis = now;
  breachAlertSlots[freeSlot].used = true;
  return true;
}

bool checkThresholdBreach(float value, float lowerWarning, float upperWarning, float lowerCritical, float upperCritical, String phase, String readings, const char *dt, uint8_t slaveId, const char *meterName) {
  
  
  loopMQTT();
  bool flag = false;
  int eventId = -1;

  bool low = lowerCritical > 0.0f && value < lowerCritical;
  bool high = upperCritical > 0.0f && value > upperCritical;

  if (low) {
    eventId = eventIds.containsKey(phase + String("_LOW")) ? eventIds[phase + String("_LOW")] : eventId;
  } else if (high) {
    eventId = eventIds.containsKey(phase + String("_HIGH")) ? eventIds[phase + String("_HIGH")] : eventId;
  }

  if (low || high) {
    const char *side = low ? "LOW" : "HIGH";
    if (breachAlertDue(phase, side, slaveId)) {
      publishBreach(String(lowerCritical), String(upperCritical), String(value), phase, "Critical", readings, dt, eventId, slaveId, meterName);
      flag = true;
    }
  }

  return flag;
}

bool checkSingleThresholdBreach(float value, float upperWarning, float upperCritical, String phase, String readings, const char *dt, uint8_t slaveId, const char *meterName) {
  loopMQTT();
  bool flag = false;
  int eventId = -1;

  if (upperCritical > 0.0f && (value > upperWarning || value > upperCritical)) {
    eventId = eventIds.containsKey(phase + String("_HIGH")) ? eventIds[phase + String("_HIGH")] : eventId;
  }

  if (upperCritical > 0.0f && value > upperCritical) {
    if (breachAlertDue(phase, "HIGH", slaveId)) {
      publishBreach1(String(upperCritical), String(value), phase, "Critical", readings, dt, eventId, slaveId, meterName);
      flag = true;
    }
  }

  return flag;
}

bool checkSingleLowerThresholdBreach(float value, float lowerWarning, float lowerCritical, String phase, String readings, const char *dt, uint8_t slaveId, const char *meterName) {
  loopMQTT();
  bool flag = false;

  if (lowerCritical > 0.0f && value < lowerCritical) {
    if (breachAlertDue(phase, "LOW", slaveId)) {
      publishLowerBreach1(String(lowerCritical), String(value), phase, "Critical", readings, dt, slaveId, meterName);
      flag = true;
    }
  }

  return flag;
}

bool checkSingleUpperCriticalThresholdBreach(float value, float upperCritical, String phase, String readings, const char *dt, uint8_t slaveId, const char *meterName) {
  loopMQTT();
  bool flag = false;
  int eventId = -1;

  if (upperCritical > 0.0f && value > upperCritical) {
    eventId = eventIds.containsKey(phase + String("_HIGH")) ? eventIds[phase + String("_HIGH")] : eventId;
  }

  if (upperCritical > 0.0f && value > upperCritical) {
    if (breachAlertDue(phase, "HIGH", slaveId)) {
      publishUpperCriticalBreach1(String(upperCritical), String(value), phase, "Critical", readings, dt, eventId, slaveId, meterName);
      flag = true;
    }
  }

  return flag;
}

void publishBreach(String thresholdLower, String thresholdUpper, String readValue, String paramBreached, String severity, String readings, const char *dt, int eventId, uint8_t slaveId, const char *meterName) {
  // if (severity.equals("Critical") && !paramBreached.equals("WATTS")) {
  //   Serial.println("*********** Turning OFF Motor due to " + paramBreached + " mismatch***********");
  //   Serial0.println("RL2OFF");
  //   delay(500);
  //   Serial0.println("RL1ON");
  //   Serial.println("RL1ON");
  //   delay(500);
  //   enableAutoRestart();
  // }
  DynamicJsonDocument doc(1024);
  doc["id"] = MAC_ID;
  doc["info"] = "Threshold has been breached";
  doc["severity"] = severity;
  doc["parameter"] = paramBreached;
  doc["slaveId"] = slaveId;
  doc["name"] = meterName;
  doc["thresholdLower"] = thresholdLower;
  doc["thresholdUpper"] = thresholdUpper;
  doc["readingFromMeter"] = readValue;
  doc["eventId"] = String(eventId);
  doc["deviceType"] = deviceTypes[deviceType];
  String alert;
  serializeJson(doc, alert);
  // storeDataIntoparticularDatedSdCardFile(dt, alert);
  if (securedMode) {
    alert = initiateEncryption(alert);
    readings = initiateEncryption(readings);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", alert.c_str());
    delay(200);
    // Serial.println(++count);
    // mqtt.publish("pqm", readings.c_str());
  }
}

void publishBreach1(String thresholdUpper, String readValue, String paramBreached, String severity, String readings, const char *dt, int eventId, uint8_t slaveId, const char *meterName) {
  // if (severity.equals("Critical")) {
  //   Serial.println("*********** Turning OFF Motor due to " + paramBreached + " mismatch***********");
  //   Serial0.println("RL2OFF");
  //   delay(500);
  //   Serial0.println("RL1ON");
  //   Serial.println("RL1ON");
  //   delay(500);
  //   enableAutoRestart();
  // }
  DynamicJsonDocument doc(1024);
  doc["id"] = MAC_ID;
  doc["info"] = "Threshold has been breached";
  doc["severity"] = severity;
  doc["parameter"] = paramBreached;
  doc["slaveId"] = slaveId;
  doc["name"] = meterName;
  doc["thresholdUpper"] = thresholdUpper;
  doc["readingFromMeter"] = readValue;
  doc["eventId"] = String(eventId);
  doc["deviceType"] = deviceTypes[deviceType];
  String alert;
  serializeJson(doc, alert);
  // storeDataIntoparticularDatedSdCardFile(dt, alert);
  if (securedMode) {
    alert = initiateEncryption(alert);
    readings = initiateEncryption(readings);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", alert.c_str());
    delay(200);
    // Serial.println(++count);
    // mqtt.publish("pqm", readings.c_str());
  }
}

void publishLowerBreach1(String thresholdLower, String readValue, String paramBreached, String severity, String readings, const char *dt, uint8_t slaveId, const char *meterName) {
  // if (severity.equals("Critical")) {
  //   Serial.println("*********** Turning OFF Motor due to " + paramBreached + " mismatch***********");
  //   Serial0.println("RL2OFF");
  //   delay(500);
  //   Serial0.println("RL1ON");
  //   Serial.println("RL1ON");
  //   delay(500);
  //   enableAutoRestart();
  // }
  DynamicJsonDocument doc(1024);
  doc["id"] = MAC_ID;
  doc["info"] = "Threshold has been breached";
  doc["severity"] = severity;
  doc["parameter"] = paramBreached;
  doc["slaveId"] = slaveId;
  doc["name"] = meterName;
  doc["thresholdLower"] = thresholdLower;
  doc["readingFromMeter"] = readValue;
  doc["deviceType"] = deviceTypes[deviceType];
  String alert;
  serializeJson(doc, alert);
  // storeDataIntoparticularDatedSdCardFile(dt, alert);
  if (securedMode) {
    alert = initiateEncryption(alert);
    readings = initiateEncryption(readings);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", alert.c_str());
    delay(200);
    // Serial.println(++count);
    // mqtt.publish("pqm", readings.c_str());
  }
}

void publishUpperCriticalBreach1(String thresholdUpper, String readValue, String paramBreached, String severity, String readings, const char *dt, int eventId, uint8_t slaveId, const char *meterName) {
  // if (severity.equals("Critical")) {
  //   Serial.println("*********** Turning OFF Motor due to " + paramBreached + " mismatch***********");
  //   Serial0.println("RL2OFF");
  //   delay(500);
  //   Serial0.println("RL1ON");
  //   Serial.println("RL1ON");
  //   delay(500);
  //   enableAutoRestart();
  // }
  DynamicJsonDocument doc(1024);
  doc["id"] = MAC_ID;
  doc["info"] = "Threshold has been breached";
  doc["severity"] = severity;
  doc["parameter"] = paramBreached;
  doc["slaveId"] = slaveId;
  doc["name"] = meterName;
  doc["thresholdUpper"] = thresholdUpper;
  doc["readingFromMeter"] = readValue;
  doc["eventId"] = String(eventId);
  doc["deviceType"] = deviceTypes[deviceType];
  String alert;
  serializeJson(doc, alert);
  // storeDataIntoparticularDatedSdCardFile(dt, alert);
  if (securedMode) {
    alert = initiateEncryption(alert);
    readings = initiateEncryption(readings);
  }
  if (mqtt.connected()) {
    mqtt.publish("pqm", alert.c_str());
    delay(200);
    // Serial.println(++count);
    // mqtt.publish("pqm", readings.c_str());
  }
}

void enableAutoRestart() {
  offByThreshold = true;
  motorOffTime = millis();  // remember when it was turned OFF
}

void disableAutoRestart() {
  offByThreshold = false;
}

void loopMQTT() {
  if (mqtt.connected()) {
    mqtt.loop();
    // Serial.println("===== MQTT CONNECTED =====");
  } else {
    Serial.println("===== MQTT DISCONNECTED =====");
  }
}

void parseData(String input) {
  std::string data = input.c_str();                                // Input data
  std::vector<std::pair<std::string, std::string>> keyValuePairs;  // Dynamic storage

  size_t start = 0, end;
  while ((end = data.find(',', start)) != std::string::npos) {
    std::string pair = data.substr(start, end - start);
    size_t separator = pair.find(':');
    if (separator != std::string::npos) {
      keyValuePairs.emplace_back(pair.substr(0, separator), pair.substr(separator + 1));
    }
    start = end + 1;
  }

  // Handle the last key-value pair
  size_t separator = data.find(':', start);
  if (separator != std::string::npos) {
    keyValuePairs.emplace_back(data.substr(start, separator - start), data.substr(separator + 1));
  }

  // Print parsed key-value pairs
  Serial.println("Parsed Key-Value Pairs:");
  for (const auto &pair : keyValuePairs) {
    String key = String(pair.first.c_str());
    key.trim();
    String value = String(pair.second.c_str());
    value.trim();
    Serial.println(key + " : " + value);
    initiateEEPROMwrite(key, value);
  }
}

void initiateEEPROMwrite(String key, String value) {
  String msgKey = String(key);
  if (!msgKey.equals("VRL") && !msgKey.equals("VRU") && !msgKey.equals("VYL") && !msgKey.equals("VYU") && !msgKey.equals("VBL") && !msgKey.equals("VBU") && !msgKey.equals("VRYL") && !msgKey.equals("VRYU") && !msgKey.equals("VYBL") && !msgKey.equals("VYBU") && !msgKey.equals("VBRL") && !msgKey.equals("VBRU") && !msgKey.equals("WATTSL") && !msgKey.equals("WATTSU") && !msgKey.equals("IRU") && !msgKey.equals("IYU") && !msgKey.equals("IBU") && !msgKey.equals("VRLW") && !msgKey.equals("VRUW") && !msgKey.equals("VYLW") && !msgKey.equals("VYUW") && !msgKey.equals("VBLW") && !msgKey.equals("VBUW") && !msgKey.equals("VRYLW") && !msgKey.equals("VRYUW") && !msgKey.equals("VYBLW") && !msgKey.equals("VYBUW") && !msgKey.equals("VBRLW") && !msgKey.equals("VBRUW") && !msgKey.equals("WATTSLW") && !msgKey.equals("WATTSUW") && !msgKey.equals("IRUW") && !msgKey.equals("IYUW") && !msgKey.equals("IBUW") && !msgKey.equals("INTERVAL") && !msgKey.equals("SAMPRATE") && !msgKey.equals("V1PU") && !msgKey.equals("V1PL") && !msgKey.equals("V1PUW") && !msgKey.equals("V1PLW") && !msgKey.equals("V2PU") && !msgKey.equals("V2PL") && !msgKey.equals("V2PUW") && !msgKey.equals("V2PLW") && !msgKey.equals("IU") && !msgKey.equals("IUW") && !msgKey.equals("PFL") && !msgKey.equals("PFLW") && !msgKey.equals("FRQU") && !msgKey.equals("FRQL") && !msgKey.equals("FRQUW") && !msgKey.equals("FRQLW") && !msgKey.equals("VTHDU") && !msgKey.equals("ITHDU") && !msgKey.equals("VDPU") && !msgKey.equals("IDPU")) {
    Serial.println("ERROR.");
    return;
  }

  int from = preferences.getInt(String(String(key) + "_FROM").c_str(), 0);  // Default to 0 if not found
  int to = preferences.getInt(String(String(key) + "_TO").c_str(), 0);      // Default to 0 if not found
  Serial.println("From : " + String(from) + ", " + "To : " + String(to));
  preferences.putString(String(key).c_str(), String(value));
  writeEEPROM(from, to, String(value));
}

void initiateEEPROMread() {
  Serial.println("************ Threshold-Data ************");
  DynamicJsonDocument thresholds(1024);
  thresholds["id"] = MAC_ID;
  thresholds["info"] = "Thresholds";
  // thresholds["VRL"] = String(preferences.getString("VRL"));
  // thresholds["VRU"] = String(preferences.getString("VRU"));
  // thresholds["VYL"] = String(preferences.getString("VYL"));
  // thresholds["VYU"] = String(preferences.getString("VYU"));
  // thresholds["VBL"] = String(preferences.getString("VBL"));
  // thresholds["VBU"] = String(preferences.getString("VBU"));
  // thresholds["VRYL"] = String(preferences.getString("VRYL"));
  // thresholds["VRYU"] = String(preferences.getString("VRYU"));
  // thresholds["VYBL"] = String(preferences.getString("VYBL"));
  // thresholds["VYBU"] = String(preferences.getString("VYBU"));
  // thresholds["VBRL"] = String(preferences.getString("VBRL"));
  // thresholds["VBRU"] = String(preferences.getString("VBRU"));
  thresholds["WATTSL"] = String(preferences.getString("WATTSL"));
  thresholds["WATTSU"] = String(preferences.getString("WATTSU"));
  // thresholds["IRU"] = String(preferences.getString("IRU"));
  // thresholds["IYU"] = String(preferences.getString("IYU"));
  // thresholds["IBU"] = String(preferences.getString("IBU"));
  // thresholds["VRLW"] = String(preferences.getString("VRLW"));
  // thresholds["VRUW"] = String(preferences.getString("VRUW"));
  // thresholds["VYLW"] = String(preferences.getString("VYLW"));
  // thresholds["VYUW"] = String(preferences.getString("VYUW"));
  // thresholds["VBLW"] = String(preferences.getString("VBLW"));
  // thresholds["VBUW"] = String(preferences.getString("VBUW"));
  // thresholds["VRYLW"] = String(preferences.getString("VRYLW"));
  // thresholds["VRYUW"] = String(preferences.getString("VRYUW"));
  // thresholds["VYBLW"] = String(preferences.getString("VYBLW"));
  // thresholds["VYBUW"] = String(preferences.getString("VYBUW"));
  // thresholds["VBRLW"] = String(preferences.getString("VBRLW"));
  // thresholds["VBRUW"] = String(preferences.getString("VBRUW"));
  thresholds["WATTSLW"] = String(preferences.getString("WATTSLW"));
  thresholds["WATTSUW"] = String(preferences.getString("WATTSUW"));
  // thresholds["IRUW"] = String(preferences.getString("IRUW"));
  // thresholds["IYUW"] = String(preferences.getString("IYUW"));
  // thresholds["IBUW"] = String(preferences.getString("IBUW"));

  thresholds["V1PL"] = String(preferences.getString("V1PL"));
  thresholds["V1PU"] = String(preferences.getString("V1PU"));
  thresholds["V1PLW"] = String(preferences.getString("V1PLW"));
  thresholds["V1PUW"] = String(preferences.getString("V1PUW"));
  thresholds["V2PL"] = String(preferences.getString("V2PL"));
  thresholds["V2PU"] = String(preferences.getString("V2PU"));
  thresholds["V2PLW"] = String(preferences.getString("V2PLW"));
  thresholds["V2PUW"] = String(preferences.getString("V2PUW"));
  thresholds["IU"] = String(preferences.getString("IU"));
  thresholds["IUW"] = String(preferences.getString("IUW"));

  thresholds["PFL"] = String(preferences.getString("PFL"));
  thresholds["PFLW"] = String(preferences.getString("PFLW"));
  thresholds["FRQU"] = String(preferences.getString("FRQU"));
  thresholds["FRQL"] = String(preferences.getString("FRQL"));
  thresholds["FRQUW"] = String(preferences.getString("FRQUW"));
  thresholds["FRQLW"] = String(preferences.getString("FRQLW"));

  thresholds["VTHDU"] = String(preferences.getString("VTHDU"));
  thresholds["ITHDU"] = String(preferences.getString("ITHDU"));

  thresholds["VDPU"] = String(preferences.getString("VDPU"));
  thresholds["IDPU"] = String(preferences.getString("IDPU"));
  thresholds["deviceType"] = deviceTypes[deviceType];

  Serial.println("*****************************************");
  String jsonString;
  serializeJson(thresholds, jsonString);
  // Publish the data
  if (mqtt.connected()) {
    Serial.println("Published Thresholds: " + String(jsonString));
    String thresholdData = String(jsonString);
    if (securedMode) {
      //thresholdData = initiateEncryption(thresholdData);
    }
    if (mqtt.publish("pqm", thresholdData.c_str())) {
      Serial.println("Thresholds published successfully.");
    } else {
      Serial.println("Error publishing Thresholds.");
    }
  }
}

// Function to write new data to EEPROM within a specified range
void writeEEPROM(int startAddress, int endAddress, String data) {
  int dataLength = data.length();

  if (dataLength > (endAddress - startAddress + 1)) {
    Serial.println("Error: Data is too long for the specified EEPROM range.");
    return;
  }

  // First, clear the EEPROM range
  clearEEPROMAt(startAddress, endAddress);

  // Write new data
  for (int i = 0; i < dataLength; i++) {
    EEPROM.write(startAddress + i, data[i]);
  }
  EEPROM.write(startAddress + dataLength, '\0');  // Null-terminate the string
  EEPROM.commit();                                // Save changes
  Serial.println("Data written to EEPROM successfully.");
}

// Function to clear EEPROM data from startAddress to endAddress
void clearEEPROMAt(int startAddress, int endAddress) {
  for (int i = startAddress; i <= endAddress; i++) {
    EEPROM.write(i, 0xFF);  // Write 0xFF to indicate erased state
  }
  EEPROM.commit();  // Save changes
  Serial.println("EEPROM cleared from " + String(startAddress) + " to " + String(endAddress) + ".");
}

// Function to read and print stored data from EEPROM
String readEEPROM(int startAddress, int endAddress) {
  String data = "";
  for (int i = startAddress; i <= endAddress; i++) {
    char value = EEPROM.read(i);
    if (value == '\0' || value == 0xFF) {  // Stop if null or empty data
      break;
    }
    // Serial.print(value);
    data += String(value);
  }
  return data;
}

// Check for update by comparing versions
bool checkForUpdate() {
  Serial.println("Start");
  HTTPClient http;
  http.begin(version_url);
  // http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);  // Enable following redirects
  int httpCode = http.GET();
  if (httpCode == HTTP_CODE_MOVED_PERMANENTLY || httpCode == HTTP_CODE_FOUND) {
    String newLocation = http.header("Location");
    Serial.println("Redirected to: " + newLocation);
    http.end();
    http.begin(newLocation);  // Follow the new URL
    httpCode = http.GET();
  }
  Serial.println("httpCode: " + String(httpCode));
  if (httpCode == HTTP_CODE_OK) {
    String latestVersion = http.getString();
    latestVersion.trim();  // Remove whitespace or newline characters
    Serial.println("Latest Version: " + latestVersion);
    Serial.println("Current Version: " + currentVersion);
    return (latestVersion != currentVersion);
  } else {
    Serial.println("Failed to check for updates. HTTP Code: " + String(httpCode));
    return false;
  }
}

String getOtaFirmwareUrl() {
  String stored = readEEPROM(OTA_URL_EEPROM_FROM, OTA_URL_EEPROM_TO);
  stored.trim();
  if (stored.length() > 0) {
    return stored;
  }
  return String(firmware_url);
}

// Perform OTA update
void performOTA() {
  HTTPClient http;
  String otaUrl = getOtaFirmwareUrl();
  Serial.print("OTA firmware URL: ");
  Serial.println(otaUrl);
  http.begin(otaUrl);
  // http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);  // Enable following redirects
  int httpCode = http.GET();
  if (httpCode == HTTP_CODE_MOVED_PERMANENTLY || httpCode == HTTP_CODE_FOUND) {
    String newLocation = http.header("Location");
    Serial.println("Redirected to: " + newLocation);
    http.end();
    http.begin(newLocation);  // Follow the new URL
    httpCode = http.GET();
  }
  if (httpCode == HTTP_CODE_OK) {
    int contentLength = http.getSize();
    bool canBegin = Update.begin(contentLength);

    if (canBegin) {
      Serial.println("Starting OTA...");
      WiFiClient &client = http.getStream();
      size_t written = Update.writeStream(client);

      if (written == contentLength && Update.end()) {
        Serial.println("OTA Update Success. Restarting...");
        ESP.restart();
      } else {
        Serial.println("OTA Update Failed. Error #: " + String(Update.getError()));
      }
    } else {
      Serial.println("Not enough space for OTA update.");
    }
  } else {
    Serial.println("Failed to fetch firmware. HTTP Code: " + String(httpCode));
  }

  http.end();
}

// Check version from server
void checkVersion() {
  Serial.println("\nChecking for updates...");
  Serial.print("Current Version: ");
  Serial.println(currentVersion);

  Serial.print("URL: http://");
  Serial.print(server);
  Serial.println(versionResource);

  http.beginRequest();
  http.get(versionResource);
  http.endRequest();

  int statusCode = http.responseStatusCode();
  Serial.print("Status code: ");
  Serial.println(statusCode);

  if (statusCode == 200) {
    String latestVersion = "";
    while (http.available()) {
      latestVersion = http.readStringUntil('\n');
      latestVersion.trim();  // Remove any whitespace or newlines
    }

    Serial.print("Latest Version: ");
    Serial.println(latestVersion);

    if (latestVersion != currentVersion) {
      Serial.println("Update available!");
      performUpdate();  // Start the update process
    } else {
      Serial.println("Already running the latest version.");
    }
  } else {
    Serial.print("Version check failed with status code: ");
    Serial.println(statusCode);

    String errorResponse = "";
    while (http.available()) {
      errorResponse += http.readString();
    }

    if (errorResponse.length() > 0) {
      Serial.println("Error response: ");
      Serial.println(errorResponse);
    }
  }
}

// Perform OTA update
void performUpdate() {
  Serial.println("\nStarting firmware update...");
  Serial.print("URL: http://");
  Serial.print(server);
  Serial.println(firmwareResource);

  // Set longer timeout for large file download
  http.setTimeout(30000);  // 30 second timeout

  http.beginRequest();
  http.get(firmwareResource);
  http.endRequest();

  int statusCode = http.responseStatusCode();
  Serial.print("Status code: ");
  Serial.println(statusCode);

  if (statusCode == 200) {
    int contentLength = http.contentLength();
    Serial.print("Content length: ");
    Serial.println(contentLength);

    if (contentLength <= 0) {
      Serial.println("Invalid content length");
      return;
    }

    if (!Update.begin(contentLength)) {
      Serial.println("Not enough space for update");
      Serial.println("Update error: " + String(Update.getError()));
      return;
    }

    Serial.println("Starting update...");

    // Use a larger buffer for faster updates
    const size_t bufferSize = 1024;  // 1KB buffer
    uint8_t buffer[bufferSize];
    size_t written = 0;
    size_t lastProgress = 0;

    while (written < contentLength) {
      // Calculate and show progress
      int progress = (written * 100) / contentLength;
      if (progress != lastProgress) {
        Serial.print("Progress: ");
        Serial.print(progress);
        Serial.println("%");
        lastProgress = progress;
      }

      // Read a chunk of data
      size_t bytesToRead = min(bufferSize, (size_t)(contentLength - written));
      size_t bytesRead = http.readBytes((char *)buffer, bytesToRead);

      if (bytesRead > 0) {
        // Write the chunk to update
        size_t bytesWritten = Update.write(buffer, bytesRead);
        if (bytesWritten == bytesRead) {
          written += bytesWritten;
        } else {
          Serial.println("Error writing to update");
          Update.abort();
          return;
        }
      } else {
        delay(100);  // Wait a bit if no data
      }
    }

    if (written == contentLength && Update.end()) {
      Serial.println("Update successful! Restarting...");
      ESP.restart();
    } else {
      Serial.println("Update failed!");
      Serial.print("Error: ");
      Serial.println(Update.getError());
      Serial.print("Written: ");
      Serial.print(written);
      Serial.print(" of ");
      Serial.println(contentLength);
    }
  } else {
    Serial.print("Failed to download firmware. Status code: ");
    Serial.println(statusCode);
  }
}

/**********************************************  SD-Card Functions ***************************************************/
// Function to check if SD card is present and accessible
bool isSDCardAccessible() {
  if (SD.cardType() == CARD_NONE) {
    Serial.println("SD Card not detected!");
    return false;
  }
  return true;
}

// Function to ensure directory and file exist
bool ensureFileExists(fs::FS &fs, const char *path) {
  // Extract directory path from file path
  String dirPath = String(path);
  int lastSlash = dirPath.lastIndexOf('/');
  if (lastSlash > 0) {
    dirPath = dirPath.substring(0, lastSlash);

    // Check if directory exists
    if (!fs.exists(dirPath.c_str())) {
      Serial.println("Directory does not exist, creating directory");
      if (!fs.mkdir(dirPath.c_str())) {
        Serial.println("Failed to create directory");
        return false;
      }
    }
  }

  // Check if file exists
  if (!fs.exists(path)) {
    Serial.println("File does not exist, creating new file");
    // Create the file first
    File file = fs.open(path, FILE_WRITE);
    if (!file) {
      Serial.println("Failed to create new file");
      return false;
    }
    file.close();
  }
  return true;
}

// Function to safely append data with error handling
bool safeAppendFile(fs::FS &fs, const char *path, const char *message) {
  if (!isSDCardAccessible()) {
    Serial.println("Cannot append: SD Card not accessible");
    return false;
  }
  // Ensure directory and file exist
  if (!ensureFileExists(fs, path)) {
    return false;
  }

  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("Failed to write Data into SD-Card");
    return false;
  }

  if (file.print("\n")) {
    if (file.print(message)) {
      Serial.println("✔");
      file.close();
      return true;
    } else {
      Serial.println("Append failed");
      file.close();
      return false;
    }
  } else {
    Serial.println("Failed to add newline");
    file.close();
    return false;
  }
}

// Initialize SD Card
bool initSDCard() {
  Serial.println("Initializing SD Card...");

  // Initialize SD Card
  spi2.begin(SD_CLK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN, spi2, 80000000)) {
    Serial.println("Card Mount Failed");
    return false;
  }

  Serial.println("SD card initialized.");
  uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("No SD card attached");
    return false;
  }

  Serial.print("SD Card Type: ");
  if (cardType == CARD_MMC) {
    Serial.println("MMC");
  } else if (cardType == CARD_SD) {
    Serial.println("SDSC");
  } else if (cardType == CARD_SDHC) {
    Serial.println("SDHC");
  } else {
    Serial.println("UNKNOWN");
  }
  return true;
}

// SD Card Functions
void listDir(fs::FS &fs, const char *dirname, uint8_t levels) {
  Serial.printf("Listing directory: %s\n", dirname);

  File root = fs.open(dirname);
  if (!root) {
    Serial.println("Failed to open directory");
    return;
  }
  if (!root.isDirectory()) {
    Serial.println("Not a directory");
    return;
  }

  File file = root.openNextFile();
  while (file) {
    if (file.isDirectory()) {
      Serial.print("  DIR : ");
      Serial.println(file.name());
      if (levels) {
        listDir(fs, file.name(), levels - 1);
      }
    } else {
      Serial.print("  FILE: ");
      Serial.print(file.name());
      Serial.print("  SIZE: ");
      Serial.println(file.size());
    }
    file = root.openNextFile();
  }
}

void createDir(fs::FS &fs, const char *path) {
  Serial.printf("Creating Dir: %s\n", path);

  // Check if directory already exists
  if (fs.exists(path)) {
    Serial.println("Directory already exists");
    return;
  }

  if (fs.mkdir(path)) {
    Serial.println("Dir created");
    // Write a test file
    // writeFile(SD, filePath, "--------------------- < START > ---------------------");
  } else {
    Serial.println("mkdir failed");
  }
}

void removeDir(fs::FS &fs, const char *path) {
  Serial.printf("Removing Dir: %s\n", path);
  if (fs.rmdir(path)) {
    Serial.println("Dir removed");
  } else {
    Serial.println("rmdir failed");
  }
}

void readFile(fs::FS &fs, const char *path) {
  Serial.printf("Reading file: %s\n", path);

  File file = fs.open(path);
  if (!file) {
    Serial.println("Failed to open file for reading");
    return;
  }

  Serial.println("Read from file: ");
  while (file.available()) {
    Serial.write(file.read());
  }
  Serial.println();
  file.close();
}

void writeFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Writing file: %s\n", path);

  // Check if file exists
  if (fs.exists(path)) {
    Serial.println("File already exists, will be overwritten");
  } else {
    Serial.println("Creating new file");
  }

  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }
  if (file.print(message)) {
    Serial.println("File written");
  } else {
    Serial.println("Write failed");
  }
  file.close();
}

void appendFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Appending to file: %s\n", path);

  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("Failed to open file for appending");
    return;
  }

  // Add newline, timestamp, and message
  if (file.print("\n")) {
    if (file.printf("%s", message)) {
      Serial.println("Message appended");
    } else {
      Serial.println("Append failed");
    }
  } else {
    Serial.println("Failed to add newline");
  }
  file.close();
}

void renameFile(fs::FS &fs, const char *path1, const char *path2) {
  Serial.printf("Renaming file %s to %s\n", path1, path2);
  if (fs.rename(path1, path2)) {
    Serial.println("File renamed");
  } else {
    Serial.println("Rename failed");
  }
}

void deleteFile(fs::FS &fs, const char *path) {
  Serial.printf("Deleting file: %s\n", path);
  if (fs.remove(path)) {
    Serial.println("File deleted");
  } else {
    Serial.println("Delete failed");
  }
}

void testFileIO(fs::FS &fs, const char *path) {
  File file = fs.open(path);
  static uint8_t buf[512];
  size_t len = 0;
  uint32_t start = millis();
  uint32_t end = start;
  if (file) {
    len = file.size();
    size_t flen = len;
    start = millis();
    while (len) {
      size_t toRead = len;
      if (toRead > 512) {
        toRead = 512;
      }
      file.read(buf, toRead);
      len -= toRead;
    }
    end = millis() - start;
    Serial.printf("%u bytes read for %u ms\n", flen, end);
    file.close();
  } else {
    Serial.println("Failed to open file for reading");
  }

  file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }

  size_t i;
  start = millis();
  for (i = 0; i < 2048; i++) {
    file.write(buf, 512);
  }
  end = millis() - start;
  Serial.printf("%u bytes written for %u ms\n", 2048 * 512, end);
  file.close();
}

bool getFileNameFromDateTime(const char *dateTime, char *fileName, size_t fileNameSize) {
  int y, m, d, hh, mm, ss;

  // Expected format: YYYY/MM/DD HH:MM:SS
  if (sscanf(dateTime, "%d/%d/%d %d:%d:%d", &y, &m, &d, &hh, &mm, &ss) != 6) {
    return false;
  }

  snprintf(fileName, fileNameSize, "/CCMS/Log/%04d-%02d-%02d.txt", y, m, d);
  return true;
}

bool isLeapYear(int y) {
  return (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
}

bool parseDateTime(const char *dateTime, int &y, int &m, int &d) {
  // Expected format: YYYY/MM/DD HH:MM:SS
  return sscanf(dateTime, "%4d/%2d/%2d %*d:%*d:%*d", &y, &m, &d) == 3;
}

long dateToDays(int y, int m, int d) {
  static const int daysBeforeMonth[] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };

  long days = 0;

  // Days from previous years
  for (int year = 1970; year < y; year++) {
    days += isLeapYear(year) ? 366 : 365;
  }

  // Days from previous months in current year
  days += daysBeforeMonth[m - 1];

  // Add leap day if past Feb in leap year
  if (m > 2 && isLeapYear(y)) {
    days += 1;
  }

  // Days in current month
  days += d - 1;

  return days;
}

bool extractDateFromFileName(const char *fileName, int &y, int &m, int &d) {
  // Expected format: YYYY-MM-DD.txt
  if (strlen(fileName) != 14) return false;

  return sscanf(fileName, "%4d-%2d-%2d.txt", &y, &m, &d) == 3;
}

void deleteOldLogFiles(fs::FS &fs, const char *dirPath, const char *currentDateTime) {
  int cy, cm, cd;

  if (!parseDateTime(currentDateTime, cy, cm, cd)) {
    Serial.println("Invalid current datetime format");
    return;
  }

  long currentDays = dateToDays(cy, cm, cd);

  File dir = fs.open(dirPath);
  if (!dir || !dir.isDirectory()) {
    Serial.println("Failed to open log directory");
    return;
  }

  File file;
  while ((file = dir.openNextFile())) {

    if (!file.isDirectory()) {
      const char *name = file.name();

      int fy, fm, fd;
      if (extractDateFromFileName(name, fy, fm, fd)) {

        long fileDays = dateToDays(fy, fm, fd);
        long diffDays = currentDays - fileDays;

        Serial.printf("Checking %s → %ld days old\n", name, diffDays);

        if (diffDays > 7) {
          Serial.printf("Deleting old file: %s\n", name);
          char fullPath[64];
          snprintf(fullPath, sizeof(fullPath), "%s/%s", myDirPath, name);
          fs.remove(fullPath);
        }
      }
    }

    file.close();
  }

  dir.close();
}
/**********************************************  ----------------- ***************************************************/
/**********************************************  < SMS-Functions > ***************************************************/
void sendSMS(char *messageText) {
  Serial.println("Sending SMS...");

  // Set SMS text mode
  SerialAT.println("AT+CMGF=1");
  delay(500);

  // Send SMS command with phone number
  Serial.print("Sending to: ");
  Serial.println(phoneNumber);
  SerialAT.print("AT+CMGS=\"");
  SerialAT.print(phoneNumber);
  SerialAT.println("\"");
  delay(500);

  // Check for ">" prompt
  if (SerialAT.find(">")) {
    // Send message content
    SerialAT.print(messageText);
    SerialAT.write(26);  // Ctrl+Z to send message
    // Serial.println("SMS sent!");

    // Wait for response
    delay(5000);

    // Read and print any response
    while (SerialAT.available()) {
      Serial.write(SerialAT.read());
    }

  } else {
    Serial.println("Failed to get prompt");
  }
}

// Alternative way to send SMS using TinyGSM library functions
void sendSMSUsingTinyGSM(char *messageText) {
  Serial.println("Sending SMS using TinyGSM...");

  // Send SMS
  if (modem.sendSMS(phoneNumber, messageText)) {
    Serial.println("SMS sent successfully");
    blinkLED(1);
  } else {
    Serial.println("SMS failed to send");
    blinkLED(3);
  }
}
/**********************************************  ----------------- ***************************************************/
void blinkLED(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(statusLED, LOW);
    delay(200);
    digitalWrite(statusLED, HIGH);
    delay(200);
  }
}
/**********************************************  ----------------- ***************************************************/
/* -------------------------- Encryption - Decryption Methods  -----------------------*/

String initiateEncryption(String plainText) {
return encryptString(plainText, hashedKey, iv);
  //return plainText;
}

String initiateDecryption(String encryptedText) {
  return decryptString(encryptedText, hashedKey, ivDecrypt);
}

void hashKey(const char *key, byte *hashedKey, size_t keyLength) {
  SHA256 sha256;
  sha256.update((const uint8_t *)key, keyLength);  // Corrected method
  sha256.finalize(hashedKey, 32);                  // Generate a 32-byte key
}

// Function to pad the input string to a multiple of 16 bytes
void padString(String &input) {
  int paddingLength = 16 - (input.length() % 16);
  for (int i = 0; i < paddingLength; i++) {
    input += (char)paddingLength;
  }
}

// Function to remove padding from the decrypted string
void unpadString(String &input) {
  int paddingLength = input[input.length() - 1];
  if (paddingLength > 0 && paddingLength <= 16) {
    input.remove(input.length() - paddingLength);
  }
}

// Function to encrypt a string using AES-256-CBC
String encryptString(const String &plainText, const byte *key, const byte *iv) {
  AES aes;
  aes.set_key(key, 32);  // Set 256-bit key

  // Pad the plaintext
  String paddedText = plainText;
  padString(paddedText);

  int paddedLength = paddedText.length();
  byte encryptedBytes[paddedLength];

  // Create a mutable copy of IV since CBC mode modifies it
  byte ivCopy[16];
  memcpy(ivCopy, iv, 16);

  // Encrypt the padded text
  aes.cbc_encrypt((byte *)paddedText.c_str(), encryptedBytes, paddedLength / 16, ivCopy);

  // Pre-allocate memory for the hex string to prevent heap fragmentation & corruption

  String encryptedText;
  encryptedText.reserve(paddedLength * 2 + 1);

  // Convert encrypted bytes to hex string
  char hex[3];
  for (int i = 0; i < paddedLength; i++) {

    sprintf(hex, "%02X", encryptedBytes[i]);
    encryptedText += hex;
  }

  return encryptedText;
}

// Function to decrypt a string using AES-256-CBC
String decryptString(const String &encryptedText, const byte *key, const byte *iv) {
  AES aes;
  aes.set_key(key, 32);  // Set 256-bit key

  // Convert hex string to byte array
  int encryptedLength = encryptedText.length() / 2;
  byte encryptedBytes[encryptedLength];

  for (int i = 0; i < encryptedLength; i++) {
    char hex[3] = { encryptedText[i * 2], encryptedText[i * 2 + 1], '\0' };
    encryptedBytes[i] = (byte)strtol(hex, NULL, 16);
  }

  // Decrypt the bytes
  byte decryptedBytes[encryptedLength];

  // Create a fresh IV copy for decryption
  byte ivCopy[16];
  memcpy(ivCopy, iv, 16);

  aes.cbc_decrypt(encryptedBytes, decryptedBytes, encryptedLength / 16, ivCopy);

  // Convert decrypted bytes to string
  String decryptedText;
  for (int i = 0; i < encryptedLength; i++) {
    decryptedText += (char)decryptedBytes[i];
  }

  // Remove padding
  unpadString(decryptedText);

  return decryptedText;
}

// ---------------- GPS METHODS ---------------- //

void enableGPS() {
  Serial.println("Enabling GPS module...");
  SerialAT.println("AT+QGPS=1");
  delay(2000);
  gpsData = SerialAT.readString();
  Serial.print("GPS Enable Response: ");
  Serial.println(gpsData);
}

bool getGPSLocation() {
  latitude = "";
  longitude = "";
  Serial.println("Requesting GPS coordinates...");
  SerialAT.println("AT+QGPSLOC=0");
  delay(2000);
  gpsData = SerialAT.readString();
  Serial.print("GPS Location: ");
  Serial.println(gpsData);
  if (gpsData.indexOf("+QGPSLOC:") != -1) {
    latitude = extractLatitude(gpsData);
    longitude = extractLongitude(gpsData);
    Serial.println("Latitude: " + String(latitude));
    Serial.println("Longitude: " + String(longitude));
    return true;
  } else {
    Serial.println("Failed to read Co-ordinates");
    return false;
  }
}

String extractLatitude(String gpsData) {
  int firstComma = gpsData.indexOf(',');
  int secondComma = gpsData.indexOf(',', firstComma + 1);
  String rawLat = gpsData.substring(firstComma + 1, secondComma);
  char latDir = gpsData.charAt(secondComma + 1);

  // Convert NMEA format (ddmm.mmmm) to decimal degrees
  float deg = rawLat.substring(0, 2).toFloat();
  float minutes = rawLat.substring(2).toFloat();
  float latitude = deg + (minutes / 60.0);

  if (latDir == 'S') latitude = -latitude;
  return String(latitude, 6);
}

String extractLongitude(String gpsData) {
  int secondComma = gpsData.indexOf(',', gpsData.indexOf(',') + 1);
  int thirdComma = gpsData.indexOf(',', secondComma + 1);
  String rawLon = gpsData.substring(secondComma + 1, thirdComma);
  char lonDir = gpsData.charAt(thirdComma + 1);

  // Convert NMEA format (dddmm.mmmm) to decimal degrees
  float deg = rawLon.substring(0, 3).toFloat();
  float minutes = rawLon.substring(3).toFloat();
  float longitude = deg + (minutes / 60.0);

  if (lonDir == 'W') longitude = -longitude;
  return String(longitude, 6);
}

/* ---------------------------- Memory Related Functions --------------------------------*/

void printMemoryInfo() {
  Serial.println("\n====== ESP32 MEMORY INFO ======");

  // -------- RAM (HEAP) --------
  uint32_t totalHeap = heap_caps_get_total_size(MALLOC_CAP_8BIT);
  uint32_t freeHeap = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  uint32_t minHeap = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);

  Serial.print("Total Heap (RAM): ");
  Serial.print(totalHeap / 1024);
  Serial.println(" KB");

  Serial.print("Free Heap (RAM): ");
  Serial.print(freeHeap / 1024);
  Serial.println(" KB");

  Serial.print("Minimum Free Heap Ever: ");
  Serial.print(minHeap / 1024);
  Serial.println(" KB");

  // -------- INTERNAL RAM DETAILS --------
  Serial.print("Free Internal RAM: ");
  Serial.print(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
  Serial.println(" KB");

  // -------- PSRAM (if available) --------
  if (psramFound()) {
    Serial.print("Total PSRAM: ");
    Serial.print(ESP.getPsramSize() / 1024);
    Serial.println(" KB");

    Serial.print("Free PSRAM: ");
    Serial.print(ESP.getFreePsram() / 1024);
    Serial.println(" KB");
  } else {
    Serial.println("PSRAM: Not available");
  }

  // -------- FLASH MEMORY --------
  Serial.print("Flash Chip Size: ");
  Serial.print(ESP.getFlashChipSize() / (1024 * 1024));
  Serial.println(" MB");

  Serial.print("Sketch Size: ");
  Serial.print(ESP.getSketchSize() / 1024);
  Serial.println(" KB");

  Serial.print("Free Sketch Space (OTA): ");
  Serial.print(ESP.getFreeSketchSpace() / 1024);
  Serial.println(" KB");

  Serial.println("================================\n");
}