#include <Wire.h>
#include <SPI.h>
#include <Adafruit_PN532.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <DFRobotDFPlayerMini.h>
#include "Credentials.h"

// PINS
#define EN_COMM   27
#define DIR_PIN   25
#define STEP_PIN  26
#define PN532_IRQ  2
#define PN532_RST  3
#define DF_TX     13
#define DF_RX     33
#define RELAY_SOLENOID 5

const int STEPS_90      = 120;
const int STEP_DELAY_US = 5000;

const char* MQTT_BROKER   = SECRET_MQTT_BROKER;
const int   MQTT_PORT     = 1883;
const char* MQTT_CLIENT   = SECRET_MQTT_CLIENT;
const char* MQTT_USER     = SECRET_MQTT_USER;
const char* MQTT_PASSWORD = SECRET_MQTT_PASSWORD;

// Topics
const char* TOPIC_CHECK  = "/check";
const char* TOPIC_OPEN   = "/open";
const char* TOPIC_DENIED = "/denied";
const char* TOPIC_SENSOR = "/sensor";
const char* TOPIC_INFO   = "/info";

//
uint8_t SELECT_APDU[] = {
  0x00, 0xA4, 0x04, 0x00,
  0x05,
  0xF0, 0x12, 0x34, 0x56, 0x78,
  0x00
};
uint8_t GET_DATA_APDU[] = { 0x80, 0xCA, 0x00, 0x00 };

Adafruit_PN532    nfc(PN532_IRQ, PN532_RST);
WiFiClient        espClient;
PubSubClient      mqttClient(espClient);
DFRobotDFPlayerMini dfPlayer;

bool dfReady = false;

void setupWiFi();
void connectMQTT();
void mqttCallback(char* topic, byte* payload, unsigned int length);
void stepMotor(int steps);
void playTrack(uint8_t track);
void publishCheckCredentials(const String& uuid);
void informAttempt(const String& uuid);
String toHexString(uint8_t* data, uint8_t len);

void setup() {
  Serial.begin(115200);

  Serial2.begin(9600, SERIAL_8N1, DF_RX, DF_TX);
  delay(800);
  if (!dfPlayer.begin(Serial2, true, true)) {
    Serial.println(F("[DF] Not found — check 1kΩ on RX, FAT32 SD, mp3 folder"));
    dfReady = false;
  } else {
    dfReady = true;
    dfPlayer.volume(25);
    delay(200);
    Serial.print(F("[DF] Ready. Files: "));
    Serial.println(dfPlayer.readFileCounts()); 
  }

  setupWiFi();

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);
  connectMQTT();

  pinMode(EN_COMM,  OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(RELAY_SOLENOID, OUTPUT);
  digitalWrite(RELAY_SOLENOID, HIGH);
  digitalWrite(EN_COMM, HIGH);
  digitalWrite(DIR_PIN,  HIGH);

  nfc.begin();
  if (!nfc.getFirmwareVersion()) {
    Serial.println("[PN532] Module not found — halting.");
    while (1);
  }
  nfc.SAMConfig();
  Serial.println("[NFC] Waiting for card/phone...");
}

void loop() {
  if (!mqttClient.connected()) connectMQTT();
  mqttClient.loop();

  if (!nfc.inListPassiveTarget()) {
    delay(300);
    return;
  }

  Serial.println("[NFC] Device detected.");

  uint8_t response[255];
  uint8_t len = sizeof(response);

  if (!nfc.inDataExchange(SELECT_APDU, sizeof(SELECT_APDU), response, &len)) {
    Serial.println("[PN532] SELECT failed."); //exception does not match.
    return;
  }

  len = sizeof(response);
  if (!nfc.inDataExchange(GET_DATA_APDU, sizeof(GET_DATA_APDU), response, &len)) {
    Serial.println("[PN532] GET DATA failed.");
    return;
  }

  if (len < 3) {
    Serial.println("[NFC] Response too short — ignoring.");
    return;
  }

  if (response[len - 2] != 0x90 || response[len - 1] != 0x00) {
    Serial.println("[NFC] Bad status bytes — possible spoofing attempt.");
    return;
  }

  String phoneID = toHexString(response, len - 2);
  playTrack(3);
  Serial.print("[NFC] ID received: ");
  Serial.println(phoneID);

  publishCheckCredentials(phoneID);

  Serial.println("────────────────────────────────");
  delay(300);
}


//helper functions
//
//
void stepMotor(int steps) {
  digitalWrite(EN_COMM, LOW);
  
  for (int i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
  digitalWrite(EN_COMM, HIGH);
}

void playTrack(uint8_t track) {
  if (!dfReady) return;
  dfPlayer.volume(15);
  dfPlayer.playMp3Folder(track);
  Serial.print(F("[DF] Playing track: "));
  Serial.println(track);
}


String toHexString(uint8_t* data, uint8_t len) {
  String s = "";
  for (uint8_t i = 0; i < len; i++) {
    if (data[i] < 0x10) s += '0';
    s += String(data[i], HEX);
  }
  s.toUpperCase();
  return s;
}


//wifi
void setupWiFi() {
  delay(100);
  Serial.println("[WiFi] Scanning for known networks...");

  for (int i = 0; i < WIFI_NETWORK_COUNT; i++) {
    Serial.print("[WiFi] Trying: ");
    Serial.println(WIFI_SSIDS[i]);
    WiFi.begin(WIFI_SSIDS[i], WIFI_PASSWORDS[i]);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 15) {
      delay(500);
      Serial.print('.');
      attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("\n[WiFi] Connected to: ");
      Serial.println(WIFI_SSIDS[i]);
      Serial.print("[WiFi] IP: ");
      Serial.println(WiFi.localIP());
      return;
    }

    Serial.println("\n[WiFi] Failed. Trying next...");
    WiFi.disconnect();
    delay(500);
  }

  Serial.println("[WiFi] All networks failed — halting.");
  while (1) delay(1000);
}

//mqtt connection
//
//
void connectMQTT() {
  while (!mqttClient.connected()) {
    Serial.println("[MQTT] Connecting...");
    if (mqttClient.connect(MQTT_CLIENT, MQTT_USER, MQTT_PASSWORD)) {
      Serial.println("[MQTT] Connected.");
      mqttClient.subscribe(TOPIC_OPEN);
      mqttClient.subscribe(TOPIC_DENIED);
      Serial.println("[MQTT] Subscribed to /open and /denied.");
    } else {
      Serial.print("[MQTT] Failed (rc=");
      Serial.print(mqttClient.state());
      Serial.println("). Retrying in 3s...");
      delay(3000);
    }
  }
}

//mqtt Handler
//
//
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String raw = "";
  for (unsigned int i = 0; i < length; i++) raw += (char)payload[i];

  Serial.print("[MQTT] Topic: ");
  Serial.print(topic);
  Serial.print(" | Payload: ");
  Serial.println(raw);

  StaticJsonDocument<256> doc;
  DeserializationError err = deserializeJson(doc, raw);
  if (err) {
    Serial.print("[MQTT] JSON parse error: ");
    Serial.println(err.c_str());
    return;
  }

  const char* uuid   = doc["uuid"]   | "";
  const char* status = doc["status"] | "";
  const char* reason = doc["reason"] | "";

  if (strlen(uuid) == 0 || strlen(status) == 0) {
    Serial.println("[MQTT] Malformed message — ignoring.");
    return;
  }

  if (String(topic) == TOPIC_OPEN && String(status) == "registered") {
    Serial.print("[DOOR] Access granted for UUID: ");
    Serial.println(uuid);
    playTrack(1); //problem

    stepMotor(STEPS_90);

  } else if (String(topic) == TOPIC_DENIED) {
    if(String(reason) == "NO_FACE_MATCH" || String(reason) == "NO_FACE_DETECTED"){
      Serial.print("[DOOR] Access denied for UUID: ");
      Serial.println(uuid);
      playTrack(4);
      informAttempt(String(uuid));
    } else{
      Serial.print("[DOOR] Access denied for UUID: ");
      Serial.println(uuid);
      playTrack(2);
      informAttempt(String(uuid));
    }
    
  } else if (String(topic) == TOPIC_OPEN && String(status) == "emergency"){
    Serial.print("[DOOR] Some accident happened. Emergency mode activated");
    //
  }
}

//mqttPublish
void publishCheckCredentials(const String& uuid) {
  StaticJsonDocument<128> doc;
  doc["uuid"] = uuid;

  char payload[128];
  serializeJson(doc, payload);

  mqttClient.publish(TOPIC_CHECK, payload);
  Serial.print("[MQTT] Published to /check: ");
  Serial.println(payload);
}

void informAttempt(const String& uuid) {
  StaticJsonDocument<128> doc;
  doc["uuid"]   = uuid;
  doc["status"] = "notRegistered"; //problem json is not correct

  char payload[128];
  serializeJson(doc, payload);

  mqttClient.publish(TOPIC_INFO, payload);
  Serial.print("[MQTT] Published to /info: ");
  Serial.println(payload);
}