#include <OneWire.h>
#include <DallasTemperature.h>
#include <Servo.h>
#include <ArduinoJson.h>
#include <SoftwareSerial.h>

#define TEMP_PIN          8
#define PH_PIN            A0
#define TURBIDITY_PIN     A1
#define TDS_PIN           A2

#define RELAY_PUMP_OUT    5
#define RELAY_AERATOR     7
#define RELAY_PUMP_IN     4

#define SERVO_PIN         6

#define TRIG_PIN           12
#define ECHO_PIN           13

SoftwareSerial espSerial(10, 11);

float PH_MIN   = 6.5;
float PH_MAX   = 8.5;
float TEMP_MIN = 25.0;
float TEMP_MAX = 30.0;
float TURB_MAX = 10.0;
float TDS_MAX  = 500.0;

float AERATOR_TEMP_ON = 29.0;
int   NIGHT_START     = 22;
int   NIGHT_END       = 6;

// ---------- FEED SCHEDULE (adjustable, hour+minute pairs) ----------
#define MAX_FEED_TIMES 6
int feedHour[MAX_FEED_TIMES]   = {6, 12, 17, 0, 0, 0};
int feedMinute[MAX_FEED_TIMES] = {0, 0, 0, 0, 0, 0};
int feedCount = 3;
int lastFeedCheckKey = -1; // hour*60+minute of the last check, prevents refiring within the same minute

// ---------- WATER LEVEL (ultrasonic threshold) ----------
float waterDistanceCm      = -1;   // -1 = no valid reading yet
float FULL_DISTANCE_CM     = 10.0; // distance (cm) at/below which the pond is considered FULL
float LOW_DISTANCE_CM      = 25.0; // distance (cm) at/above which the pond is considered NOT FULL (needs refill)
float OVERFLOW_DISTANCE_CM = 5.0;  // distance (cm) at/below which water is dangerously high — force drain
bool  pondFull = false;            // latched — only flips at the thresholds above, so it doesn't chatter in between
bool  overflowing = false;         // latched — set at OVERFLOW_DISTANCE_CM, cleared once back below the FULL mark
unsigned long lastLevelRead = 0;
unsigned long lastValidLevelMs = 0;
const unsigned long LEVEL_STALE_MS = 5000; // no valid echo for this long = level unknown, refill pump is blocked

OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);
Servo feederServo;

float temperature  = 25.0;
bool  tempValid    = false; // false until the DS18B20 returns a real reading
float phLevel      = 0;
float turbidityNTU = 0;
float tdsLevel     = 0;

bool badPH   = false;
bool badTurb = false;
bool badTDS  = false;

bool pumpOutOn = false;
bool pumpInOn  = false;
bool aeratorOn = false;

bool autoFeedOn    = true;
bool autoPumpOutOn = true;
bool autoPumpInOn  = true;
bool autoAeratorOn = true;

unsigned long lastSensorRead = 0;
unsigned long lastSerialSend = 0;

// TDS is sampled a little at a time from loop() instead of in one blocking
// burst — SoftwareSerial only buffers 64 bytes, so long delay()s drop commands.
#define TDS_SAMPLES 30
int tdsBuf[TDS_SAMPLES];
int tdsIndex = 0;
bool tdsBufFilled = false;
unsigned long lastTdsSample = 0;

int currentHour   = 0;
int currentMinute = 0;

// --- Non-blocking feeder state machine ---
// Tuned for a fast dump-and-retract cup mechanism: quick sweep, short hold,
// to minimize how long the hole is exposed and limit feed dropped per cycle.
enum FeedState { FEED_IDLE, FEED_OPENING, FEED_HOLDING, FEED_CLOSING };
FeedState feedState = FEED_IDLE;
unsigned long feedStepTime = 0;
int servoPos = 0;
const int SERVO_CLOSED = 180;
const int SERVO_OPEN   = 0;
int SERVO_STEP_MS = 4;      // ms per degree — fast sweep
int HOLD_MS       = 2000;    // ms hole stays aligned — just enough to dump feed

void setup() {
  Serial.begin(9600);
  espSerial.begin(9600);

  tempSensor.begin();
  // Non-blocking: requestTemperatures() returns immediately and the result is
  // read on the next readSensors() pass (conversion takes ~750ms, we read every 3s).
  // Requesting once here means the first read isn't the DS18B20's 85°C power-on value.
  tempSensor.setWaitForConversion(false);
  tempSensor.requestTemperatures();

  feederServo.attach(SERVO_PIN);
  feederServo.write(SERVO_CLOSED);
  servoPos = SERVO_CLOSED;

  pinMode(RELAY_PUMP_OUT, OUTPUT); digitalWrite(RELAY_PUMP_OUT, HIGH);
  pinMode(RELAY_AERATOR,  OUTPUT); digitalWrite(RELAY_AERATOR,  HIGH);
  pinMode(RELAY_PUMP_IN,  OUTPUT); digitalWrite(RELAY_PUMP_IN,  HIGH);

  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  Serial.println(F("=== Fish Pond System Started ==="));
}

void loop() {
  unsigned long now = millis();

  if (now - lastTdsSample >= 10) {
    sampleTDS();
    lastTdsSample = now;
  }

  if (now - lastSensorRead >= 3000) {
    readSensors();
    lastSensorRead = now;
  }

  if (now - lastLevelRead >= 1000) {
    updateWaterLevel();
    lastLevelRead = now;
  }

  if (now - lastSerialSend >= 5000) {
    sendDataToESP();
    lastSerialSend = now;
  }

  if (autoPumpOutOn) controlPumpOut();
  if (autoPumpInOn)  controlPumpIn();
  if (autoAeratorOn) controlAerator();

  updateFeeder();
  receiveCommandFromESP();
}

void readSensors() {
  float t = tempSensor.getTempCByIndex(0); // result of the previous request
  tempValid = (t != DEVICE_DISCONNECTED_C);
  if (tempValid) temperature = t;          // keep last good value if the probe drops out
  tempSensor.requestTemperatures();        // start the next conversion

  int phRaw = analogRead(PH_PIN);
  float phVoltage = phRaw * (5.0 / 1023.0);
  phLevel = -6.23252 * phVoltage + 22.76862;

  int turbRaw = analogRead(TURBIDITY_PIN);
  float turbVoltage = turbRaw * (5.0 / 1023.0);
  turbidityNTU = voltageToNTU(turbVoltage);

  tdsLevel = readTDS(tempValid ? temperature : 25.0);

  badPH   = phLevel < PH_MIN || phLevel > PH_MAX;
  badTurb = turbidityNTU > TURB_MAX;
  badTDS  = tdsLevel > TDS_MAX;

  Serial.print(F("Temp: "));
  if (tempValid) Serial.print(temperature); else Serial.print(F("ERR"));
  Serial.print(F("C  pH: "));   Serial.print(phLevel);
  Serial.print(F("  Turb: "));  Serial.print(turbidityNTU);
  Serial.print(F(" NTU  TDS: ")); Serial.print(tdsLevel);
  Serial.println(F(" ppm"));
}

void sampleTDS() {
  tdsBuf[tdsIndex] = analogRead(TDS_PIN);
  tdsIndex++;
  if (tdsIndex >= TDS_SAMPLES) {
    tdsIndex = 0;
    tdsBufFilled = true;
  }
}

float readTDS(float temp) {
  int n = tdsBufFilled ? TDS_SAMPLES : tdsIndex;
  if (n == 0) return 0;

  long sum = 0;
  for (int i = 0; i < n; i++) sum += tdsBuf[i];
  float avgRaw = (float)sum / n;
  float voltage = avgRaw * (5.0 / 1023.0);
  float compensationCoeff = 1.0 + 0.02 * (temp - 25.0);
  float compVoltage = voltage / compensationCoeff;

  float tds = (133.42 * pow(compVoltage, 3)
             - 255.86 * pow(compVoltage, 2)
             + 857.39 * compVoltage) * 0.5;

  return tds;
}

float voltageToNTU(float voltage) {
  if (voltage < 2.5) return 3000;
  if (voltage < 3.0) return 1000;
  if (voltage < 3.5) return 500;
  if (voltage < 3.8) return 100;
  if (voltage < 4.0) return 50;
  if (voltage < 4.2) return 25;
  if (voltage < 4.4) return 10;
  return 0;
}

// ---------- WATER LEVEL (ultrasonic) ----------
float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout ≈ 5m max range
  if (duration == 0) return -1; // no echo — treat as bad reading
  return duration * 0.0343 / 2.0; // speed of sound -> cm
}

bool levelKnown() {
  return lastValidLevelMs != 0 && millis() - lastValidLevelMs < LEVEL_STALE_MS;
}

void updateWaterLevel() {
  float d = readUltrasonicCm();
  if (d >= 0) {
    waterDistanceCm = d;
    lastValidLevelMs = millis();

    // Latched with a gap between the two thresholds = built-in hysteresis:
    // readings in between don't flip the state, so pumps don't chatter.
    if (waterDistanceCm <= FULL_DISTANCE_CM) pondFull = true;
    else if (waterDistanceCm >= LOW_DISTANCE_CM) pondFull = false;

    if (waterDistanceCm <= OVERFLOW_DISTANCE_CM) overflowing = true;
    else if (waterDistanceCm > FULL_DISTANCE_CM) overflowing = false;
  }

  // Sensor stopped answering — don't act on a stale reading.
  if (!levelKnown()) {
    overflowing = false;
    waterDistanceCm = -1;
  }
}

// ---------- PUMP OUT ----------
void controlPumpOut() {
  bool qualityBad = badPH || badTurb || badTDS;
  setPumpOut(qualityBad || overflowing);
}

void setPumpOut(bool on) {
  if (on == pumpOutOn) return;
  digitalWrite(RELAY_PUMP_OUT, on ? LOW : HIGH);
  pumpOutOn = on;
  Serial.println(on ? F("[PUMP] OUT started") : F("[PUMP] OUT stopped"));
}

// ---------- PUMP IN ----------
void controlPumpIn() {
  bool qualityBad  = badPH || badTurb || badTDS;
  bool needsRefill = !pondFull;
  // Never fill blind (no level reading) or while already at the overflow mark.
  bool safeToFill  = levelKnown() && !overflowing;
  setPumpIn(safeToFill && (qualityBad || needsRefill));
}

void setPumpIn(bool on) {
  if (on == pumpInOn) return;
  digitalWrite(RELAY_PUMP_IN, on ? LOW : HIGH);
  pumpInOn = on;
  Serial.println(on ? F("[PUMP] IN started") : F("[PUMP] IN stopped"));
}

// ---------- AERATOR ----------
void controlAerator() {
  // Handles windows that cross midnight (22→6) and ones that don't (1→5).
  bool nightTime = (NIGHT_START > NIGHT_END)
                 ? (currentHour >= NIGHT_START || currentHour < NIGHT_END)
                 : (currentHour >= NIGHT_START && currentHour < NIGHT_END);
  bool hotWater  = tempValid && (temperature > AERATOR_TEMP_ON);
  bool shouldRun = nightTime || hotWater || badTurb || badTDS;
  setAerator(shouldRun);
}

void setAerator(bool on) {
  if (on == aeratorOn) return;
  digitalWrite(RELAY_AERATOR, on ? LOW : HIGH);
  aeratorOn = on;
  Serial.println(on ? F("[AERATOR] ON") : F("[AERATOR] OFF"));
}

// ---------- FEEDING SCHEDULE (checked every time a fresh minute arrives) ----------
void checkFeedingSchedule() {
  int key = currentHour * 60 + currentMinute;
  if (key == lastFeedCheckKey) return;
  lastFeedCheckKey = key;

  if (!autoFeedOn) return;

  for (int i = 0; i < feedCount; i++) {
    if (currentHour == feedHour[i] && currentMinute == feedMinute[i]) {
      if (turbidityNTU > TURB_MAX) {
        Serial.println(F("[FEED] Skipped — turbidity too high"));
      } else {
        startFeed();
      }
    }
  }
}

void startFeed() {
  if (feedState != FEED_IDLE) return; // already feeding, ignore
  Serial.println(F("[FEED] Dispensing..."));
  feedState = FEED_OPENING;
  feedStepTime = millis();
}

void updateFeeder() {
  if (feedState == FEED_IDLE) return;
  unsigned long now = millis();

  switch (feedState) {
    case FEED_OPENING:
      if (now - feedStepTime >= (unsigned long)SERVO_STEP_MS) {
        feedStepTime = now;
        moveServoStep(SERVO_OPEN);
        if (servoPos == SERVO_OPEN) {
          feedState = FEED_HOLDING;
          feedStepTime = now;
        }
      }
      break;

    case FEED_HOLDING:
      if (now - feedStepTime >= (unsigned long)HOLD_MS) {
        feedState = FEED_CLOSING;
        feedStepTime = now;
      }
      break;

    case FEED_CLOSING:
      if (now - feedStepTime >= (unsigned long)SERVO_STEP_MS) {
        feedStepTime = now;
        moveServoStep(SERVO_CLOSED);
        if (servoPos == SERVO_CLOSED) {
          feedState = FEED_IDLE;
          Serial.println(F("[FEED] Done"));
        }
      }
      break;

    default: break;
  }
}

void moveServoStep(int target) {
  if (servoPos < target) servoPos++;
  else if (servoPos > target) servoPos--;
  feederServo.write(servoPos);
}

void sendDataToESP() {
  // Detach the servo while sending — SoftwareSerial's timing briefly disables
  // interrupts, which can collide with Servo's Timer1 pulse and make it twitch.
  // Only safe to detach when it's not actively mid-feed.
  bool servoWasActive = (feedState != FEED_IDLE);
  if (!servoWasActive) feederServo.detach();

  JsonDocument doc;
  if (tempValid) doc["temp"] = temperature;
  else           doc["temp"] = nullptr; // dashboard shows "sensor not detected"
  doc["ph"]          = phLevel;
  doc["turb"]        = turbidityNTU;
  doc["tds"]         = tdsLevel;
  doc["waterDist"]   = waterDistanceCm;
  doc["pondFull"]    = pondFull;
  doc["pumpOut"]     = pumpOutOn;
  doc["pumpIn"]      = pumpInOn;
  doc["aer"]         = aeratorOn;
  doc["feed"]        = autoFeedOn;
  doc["autoPumpOut"] = autoPumpOutOn;
  doc["autoPumpIn"]  = autoPumpInOn;
  doc["autoAer"]     = autoAeratorOn;

  JsonArray ft = doc["feedTimes"].to<JsonArray>();
  for (int i = 0; i < feedCount; i++) {
    JsonObject o = ft.add<JsonObject>();
    o["h"] = feedHour[i];
    o["m"] = feedMinute[i];
  }

  serializeJson(doc, espSerial);
  espSerial.println();

  if (!servoWasActive) {
    feederServo.attach(SERVO_PIN);
    feederServo.write(servoPos); // restore exact held angle
  }
}

// ArduinoJson 7 replacement for the deprecated containsKey()
bool has(JsonDocument& d, const char* key) {
  return !d[key].isNull();
}

void receiveCommandFromESP() {
  if (espSerial.available()) {
    String raw = espSerial.readStringUntil('\n');
    raw.trim();
    if (raw.length() == 0) return;

    JsonDocument cmd;
    DeserializationError err = deserializeJson(cmd, raw);
    if (err) return;

    // Time sync from ESP (or a manual override) — update, then check the
    // feed schedule once against whatever changed.
    bool timeUpdated = false;
    if (has(cmd, "hour"))   { currentHour   = constrain((int)cmd["hour"],   0, 23); timeUpdated = true; }
    if (has(cmd, "minute")) { currentMinute = constrain((int)cmd["minute"], 0, 59); timeUpdated = true; }
    if (timeUpdated) checkFeedingSchedule();

    if (has(cmd, "pumpOut")) {
      autoPumpOutOn = false;
      setPumpOut(cmd["pumpOut"].as<String>() == "ON");
    }
    if (has(cmd, "pumpIn")) {
      autoPumpInOn = false;
      setPumpIn(cmd["pumpIn"].as<String>() == "ON");
    }
    if (has(cmd, "aer")) {
      autoAeratorOn = false;
      setAerator(cmd["aer"].as<String>() == "ON");
    }

    if (cmd["feed"] == "NOW") startFeed();

    if (has(cmd, "autoFeed"))    autoFeedOn    = cmd["autoFeed"];
    if (has(cmd, "autoPumpOut")) autoPumpOutOn = cmd["autoPumpOut"];
    if (has(cmd, "autoPumpIn"))  autoPumpInOn  = cmd["autoPumpIn"];
    if (has(cmd, "autoAer"))     autoAeratorOn = cmd["autoAer"];

    // Adjustable feed schedule: [{"h":6,"m":0}, {"h":12,"m":30}, ...]
    if (has(cmd, "feedTimes")) {
      JsonArray arr = cmd["feedTimes"].as<JsonArray>();
      int n = 0;
      for (JsonObject t : arr) {
        if (n >= MAX_FEED_TIMES) break;
        feedHour[n]   = constrain(t["h"] | 0, 0, 23);
        feedMinute[n] = constrain(t["m"] | 0, 0, 59);
        n++;
      }
      feedCount = n;
      lastFeedCheckKey = -1; // force a re-check against the new schedule
      Serial.print(F("[FEED] New schedule set, count="));
      Serial.println(feedCount);
    }

    if (has(cmd, "phMin"))   PH_MIN   = cmd["phMin"];
    if (has(cmd, "phMax"))   PH_MAX   = cmd["phMax"];
    if (has(cmd, "tempMin")) TEMP_MIN = cmd["tempMin"];
    if (has(cmd, "tempMax")) TEMP_MAX = cmd["tempMax"];
    if (has(cmd, "turbMax")) TURB_MAX = cmd["turbMax"];
    if (has(cmd, "tdsMax"))  TDS_MAX  = cmd["tdsMax"];

    if (has(cmd, "aerTempOn"))  AERATOR_TEMP_ON = cmd["aerTempOn"];
    if (has(cmd, "nightStart")) NIGHT_START     = cmd["nightStart"];
    if (has(cmd, "nightEnd"))   NIGHT_END       = cmd["nightEnd"];

    // Adjustable ultrasonic thresholds (cm)
    if (has(cmd, "fullDistanceCm"))     FULL_DISTANCE_CM     = cmd["fullDistanceCm"];
    if (has(cmd, "lowDistanceCm"))      LOW_DISTANCE_CM      = cmd["lowDistanceCm"];
    if (has(cmd, "overflowDistanceCm")) OVERFLOW_DISTANCE_CM = cmd["overflowDistanceCm"];

    if (has(cmd, "servoStepMs")) SERVO_STEP_MS = cmd["servoStepMs"];
    if (has(cmd, "holdMs"))      HOLD_MS       = cmd["holdMs"];

    Serial.print(F("[CMD] Received: "));
    Serial.println(raw);
  }
}