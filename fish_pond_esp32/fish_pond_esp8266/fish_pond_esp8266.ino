#include <ESP8266WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <NTPClient.h>
#include <WiFiUdp.h>
#include <SoftwareSerial.h>
#include <WiFiManager.h>
#include <LittleFS.h>

// Password of the "FishPond_Setup" configuration access point (min. 8 characters). Set your own value before flashing.
#define SETUP_AP_PASSWORD "CHANGE_ME_SETUP_PW"

#define ARD_RX_PIN 4
#define ARD_TX_PIN 5
SoftwareSerial ardSerial(ARD_RX_PIN, ARD_TX_PIN, false);

// Hold this button (confirmed GPIO0) for 3 seconds while running to force
// the setup portal back open — see checkResetButton() below.
#define RESET_BUTTON_PIN 0

// ---------- Settings loaded from the portal (not hardcoded) ----------
char mqttHost[80] = "";
char mqttPort[6]  = "8883";
char mqttUser[40] = "";
char mqttPass[40] = "";

const char* CLIENT_ID     = "FishPondESP8266";
const char* TOPIC_SENSORS = "pond/sensors";
const char* TOPIC_CONTROL = "pond/control";
const char* TOPIC_STATUS  = "pond/status";

unsigned long buttonHeldSince = 0;
const unsigned long RESET_HOLD_MS = 3000; // hold for 3 seconds to trigger reset

BearSSL::WiFiClientSecure wifiClient;
PubSubClient mqtt(wifiClient);
WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org", 28800);

int lastSentMinute = -1;            // minute last pushed to the Arduino
unsigned long lastReconnect = 0;
unsigned long lastWifiRetry = 0;
String lastSensorData = "";
bool shouldSaveConfig = false;

void saveConfigCallback() {
  shouldSaveConfig = true;
}

void loadConfig() {
  if (!LittleFS.begin()) {
    Serial.println("[FS] Mount failed, formatting...");
    LittleFS.format();
    LittleFS.begin();
    return;
  }
  if (!LittleFS.exists("/config.json")) return;

  File f = LittleFS.open("/config.json", "r");
  if (!f) return;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.println("[FS] Config JSON invalid");
    return;
  }

  strlcpy(mqttHost, doc["mqttHost"] | "", sizeof(mqttHost));
  strlcpy(mqttPort, doc["mqttPort"] | "8883", sizeof(mqttPort));
  strlcpy(mqttUser, doc["mqttUser"] | "", sizeof(mqttUser));
  strlcpy(mqttPass, doc["mqttPass"] | "", sizeof(mqttPass));
  Serial.println("[FS] Config loaded");
}

void saveConfig() {
  JsonDocument doc;
  doc["mqttHost"] = mqttHost;
  doc["mqttPort"] = mqttPort;
  doc["mqttUser"] = mqttUser;
  doc["mqttPass"] = mqttPass;

  File f = LittleFS.open("/config.json", "w");
  if (!f) {
    Serial.println("[FS] Failed to open config for writing");
    return;
  }
  serializeJson(doc, f);
  f.close();
  Serial.println("[FS] Config saved");
}

void setup() {
  Serial.begin(9600);
  ardSerial.begin(9600, SWSERIAL_8N1, ARD_RX_PIN, ARD_TX_PIN, false, 256);
  pinMode(RESET_BUTTON_PIN, INPUT_PULLUP);

  Serial.println("=== Fish Pond ESP8266 Bridge Starting ===");

  loadConfig();

  WiFiManagerParameter customMqttHost("host", "MQTT Broker Host (e.g. xxxx.hivemq.cloud)", mqttHost, 80);
  WiFiManagerParameter customMqttPort("port", "MQTT TLS Port (8883 - not the 8884 WebSocket port)", mqttPort, 6);
  WiFiManagerParameter customMqttUser("user", "MQTT Username", mqttUser, 40);
  WiFiManagerParameter customMqttPass("pass", "MQTT Password", mqttPass, 40);

  WiFiManager wm;
  wm.setSaveConfigCallback(saveConfigCallback);
  wm.addParameter(&customMqttHost);
  wm.addParameter(&customMqttPort);
  wm.addParameter(&customMqttUser);
  wm.addParameter(&customMqttPass);
  wm.setConfigPortalTimeout(180); // give up and retry later if nobody connects within 3 min

  // Portal name students see when they scan for WiFi networks
  bool connected = wm.autoConnect("FishPond_Setup", SETUP_AP_PASSWORD);

  if (!connected) {
    Serial.println("[WiFi] Setup timed out — restarting to try again");
    delay(3000);
    ESP.restart();
  }

  Serial.println("[WiFi] Connected!");
  Serial.print("[WiFi] IP: ");
  Serial.println(WiFi.localIP());

  // Pull the (possibly just-entered) values back out of the portal fields
  strlcpy(mqttHost, customMqttHost.getValue(), sizeof(mqttHost));
  strlcpy(mqttPort, customMqttPort.getValue(), sizeof(mqttPort));
  strlcpy(mqttUser, customMqttUser.getValue(), sizeof(mqttUser));
  strlcpy(mqttPass, customMqttPass.getValue(), sizeof(mqttPass));

  if (shouldSaveConfig) saveConfig();
  if (strlen(mqttHost) == 0) {
    Serial.println("[MQTT] No broker host set — hold the button 3s to reopen the setup portal");
  }

  wifiClient.setInsecure(); // skips cert validation — fine for a hobby project

  mqtt.setServer(mqttHost, atoi(mqttPort));
  mqtt.setCallback(onMQTTMessage);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);

  connectMQTT();

  timeClient.begin();
  timeClient.update();

  Serial.println("=== ESP8266 Ready ===");
}

void checkResetButton() {
  if (digitalRead(RESET_BUTTON_PIN) == LOW) {
    if (buttonHeldSince == 0) {
      buttonHeldSince = millis();
      Serial.println("[Setup] Button press detected, timing started");
    } else if (millis() - buttonHeldSince >= RESET_HOLD_MS) {
      Serial.println("[Setup] 3s reached, resetting...");

      WiFiManager wm;
      wm.resetSettings();
      Serial.println("[Setup] resetSettings() called");

      bool removed = LittleFS.remove("/config.json");
      Serial.print("[Setup] config.json removed: ");
      Serial.println(removed ? "true" : "false");

      delay(500);
      Serial.println("[Setup] Restarting now...");
      ESP.restart();
    }
  } else {
    buttonHeldSince = 0; // released early, cancel
  }
}

void loop() {
  checkResetButton();

  if (WiFi.status() != WL_CONNECTED) {
    // WiFiManager already got us connected once; if the saved network drops
    // (router reboot, out of range), just retry rather than reopening the portal.
    // Non-blocking, so Arduino data and the reset button keep being handled.
    if (millis() - lastWifiRetry >= 10000) {
      lastWifiRetry = millis();
      Serial.println("[WiFi] Disconnected — reconnecting...");
      WiFi.reconnect();
    }
  } else if (!mqtt.connected()) {
    unsigned long now = millis();
    if (now - lastReconnect >= 5000) {
      lastReconnect = now;
      connectMQTT();
    }
  }
  mqtt.loop();

  readFromArduino();

  sendTimeToArduino();

  yield();
}

void connectMQTT() {
  Serial.print("[MQTT] Connecting to broker...");

  // Last-will: if the ESP drops off, the broker publishes "offline" for us,
  // so the dashboard can tell "broker connected" apart from "pond online".
  bool ok = mqtt.connect(CLIENT_ID, mqttUser, mqttPass,
                         TOPIC_STATUS, 1, true, "{\"status\":\"offline\"}");

  if (ok) {
    Serial.println(" Connected!");
    mqtt.subscribe(TOPIC_CONTROL);
    mqtt.publish(TOPIC_STATUS, "{\"status\":\"online\"}", true);
  } else {
    Serial.print(" Failed, rc=");
    Serial.println(mqtt.state());
  }
}

void readFromArduino() {
  if (ardSerial.available()) {
    String raw = ardSerial.readStringUntil('\n');
    raw.trim();
    if (raw.length() == 0) return;

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, raw);
    if (err) {
      Serial.print("[Arduino] Bad JSON: ");
      Serial.println(raw);
      return;
    }

    lastSensorData = raw;

    if (mqtt.connected()) {
      mqtt.publish(TOPIC_SENSORS, raw.c_str());
    }
  }
}

void onMQTTMessage(char*, byte* payload, unsigned int length) {
  String message = "";
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }
  Serial.print("[MQTT] Command received: ");
  Serial.println(message);
  ardSerial.println(message);
}

// Pushes the time to the Arduino whenever the minute changes. A fixed 60s
// timer drifts and can skip a minute, which would silently miss a feeding.
void sendTimeToArduino() {
  timeClient.update();                  // only actually queries NTP every 60s
  if (!timeClient.isTimeSet()) return;  // never send 00:00 before NTP answers

  int minute = timeClient.getMinutes();
  if (minute == lastSentMinute) return;
  lastSentMinute = minute;

  JsonDocument doc;
  doc["hour"]   = timeClient.getHours();
  doc["minute"] = minute;

  String output;
  serializeJson(doc, output);
  ardSerial.println(output);
}