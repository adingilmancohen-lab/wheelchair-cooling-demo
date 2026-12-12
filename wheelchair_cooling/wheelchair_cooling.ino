// Wheelchair cooling prototype v6
// Sends sensor data to the browser dashboard (gui/demo_dashboard.html)
// Heat alert: LED + haptic pulse together 3 times, then LED stays on
// Switch: each click toggles the fan relay on/off
// Commands over serial: 'h' = trigger heat warning, 'c' = clear it
//
// Board: Arduino UNO R4 Minima
// Libraries: "DHT sensor library" (Adafruit), "SparkFun Qwiic Haptic Driver DA7280"
//
// Wiring:
//   Air DHT22 data    -> pin 2   (VCC 5V, GND)
//   Globe DHT22 data  -> pin 3   (VCC 5V, GND)  [inside black ping-pong ball]
//   Switch            -> pin 4 and GND
//   Relay IN          -> pin 7   (VCC 5V, GND)
//   LED               -> pin 8 -> 220 ohm resistor -> LED long leg; short leg -> GND
//   DA7280 haptic     -> SDA, SCL, 3.3V, GND
//
// Serial output (9600 baud), one message per line:
//   DATA,airC,humidity,globeC,wetBulbC,wbgtC,alert,forced,fan   (every 2.5 s)
//   STATE,alert,forced,fan                                      (whenever these change)
//   anything else = plain status message

#include <Wire.h>
#include <DHT.h>
#include <math.h>
#include <Haptic_Driver.h>

// ---------- Pins ----------
const int AIR_PIN    = 2;   // DHT22 in the shade
const int GLOBE_PIN  = 3;   // DHT22 inside the black ping-pong ball
const int SWITCH_PIN = 4;   // switch: one wire here, other wire to GND
const int RELAY_PIN  = 7;   // relay module IN
const int LED_PIN    = 8;   // alert LED through resistor

// ---------- Settings you can change ----------
const bool SWITCH_NORMALLY_CLOSED = false; // true if action happens on release
const bool RELAY_ACTIVE_LOW = true;        // flip if fan on/off is reversed

// AUTO_ALERT: false = only the dashboard button / 'h' triggers the warning (indoor demo).
//             true  = the warning also triggers from the WBGT reading.
const bool AUTO_ALERT = false;

const bool  DEMO_MODE = true;   // (AUTO_ALERT only) trigger just above room level
const float DEMO_RISE = 1.5;    // (AUTO_ALERT only) degrees C WBGT rise needed

float wbgtOn  = 26.0;   // (AUTO_ALERT only) alert ON at/above this (C WBGT)
float wbgtOff = 25.0;   // (AUTO_ALERT only) alert OFF at/below this

const int HAPTIC_STRENGTH = 60;           // 0-127; raise for a stronger buzz
const int PULSE_COUNT = 3;                // how many flashes/buzzes when alert starts
const unsigned long PULSE_ON_MS  = 300;   // length of each flash/buzz
const unsigned long PULSE_OFF_MS = 300;   // gap between flashes/buzzes
const unsigned long READ_EVERY_MS = 2500; // DHT22 needs 2+ s between reads
const unsigned long DEBOUNCE_MS = 40;     // raise to 80 if one click counts twice

// ---------- Objects and state ----------
DHT airSensor(AIR_PIN, DHT22);
DHT globeSensor(GLOBE_PIN, DHT22);
Haptic_Driver hapDrive;

bool fanOn = false;
bool tooHot = false;
bool forcedHot = false;   // set by 'h' command
bool hapticReady = false;
unsigned long lastRead = 0;

// Alert pulse pattern: steps alternate on, off, on, off...
bool patternRunning = false;
int patternStep = 0;
unsigned long patternStepStart = 0;

const bool PRESSED_LEVEL = SWITCH_NORMALLY_CLOSED ? HIGH : LOW;
bool lastSwitchReading;
bool switchState;
unsigned long lastSwitchChange = 0;

// ---------- Heat math ----------
float wetBulbC(float t, float rh) {   // Stull (2011)
  return t * atan(0.151977 * sqrt(rh + 8.313659))
       + atan(t + rh) - atan(rh - 1.676331)
       + 0.00391838 * pow(rh, 1.5) * atan(0.023101 * rh)
       - 4.686035;
}

float wbgtC(float airT, float rh, float globeT) {
  return 0.7 * wetBulbC(airT, rh) + 0.2 * globeT + 0.1 * airT;
}

bool readAll(float &airT, float &rh, float &globeT) {
  airT   = airSensor.readTemperature();
  rh     = airSensor.readHumidity();
  globeT = globeSensor.readTemperature();
  return !(isnan(airT) || isnan(rh) || isnan(globeT));
}

// ---------- Messages to the dashboard ----------
void sendState() {
  Serial.print("STATE,");
  Serial.print(tooHot ? 1 : 0);    Serial.print(",");
  Serial.print(forcedHot ? 1 : 0); Serial.print(",");
  Serial.println(fanOn ? 1 : 0);
}

// ---------- Outputs ----------
void setFan(bool on) {
  fanOn = on;
  bool pinHigh = RELAY_ACTIVE_LOW ? !on : on;
  digitalWrite(RELAY_PIN, pinHigh ? HIGH : LOW);
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);   // on-board "L" light = fan state
}

// Turns LED and haptic on or off together
void setPulse(bool on) {
  digitalWrite(LED_PIN, on ? HIGH : LOW);
  if (hapticReady) hapDrive.setVibrate(on ? HAPTIC_STRENGTH : 0);
}

void startAlertPattern() {
  if (hapticReady) hapDrive.clearIrq(hapDrive.getIrqEvent());  // clear leftover error flags
  patternRunning = true;
  patternStep = 0;
  patternStepStart = millis();
  setPulse(true);
}

// Called constantly; moves the pulse pattern along without freezing the program
void updateAlertPattern() {
  if (!patternRunning) return;
  unsigned long stepLen = (patternStep % 2 == 0) ? PULSE_ON_MS : PULSE_OFF_MS;
  if (millis() - patternStepStart < stepLen) return;

  patternStep++;
  patternStepStart = millis();

  if (patternStep >= PULSE_COUNT * 2) {   // all pulses done
    patternRunning = false;
    if (hapticReady) hapDrive.setVibrate(0);
    digitalWrite(LED_PIN, HIGH);          // LED stays on while too hot
    return;
  }
  setPulse(patternStep % 2 == 0);         // even steps = on, odd = off
}

void raiseAlert(const char *msg) {
  tooHot = true;
  startAlertPattern();
  Serial.println(msg);
  sendState();
}

void clearAlert(const char *msg) {
  tooHot = false;
  patternRunning = false;
  setPulse(false);   // LED off, haptic off
  Serial.println(msg);
  sendState();
}

// ---------- Switch ----------
void checkSwitch() {
  bool reading = digitalRead(SWITCH_PIN);
  if (reading != lastSwitchReading) {
    lastSwitchChange = millis();
    lastSwitchReading = reading;
  }
  if (millis() - lastSwitchChange > DEBOUNCE_MS && reading != switchState) {
    switchState = reading;
    if (switchState == PRESSED_LEVEL) {   // just clicked
      setFan(!fanOn);
      Serial.println(fanOn ? "Switch clicked: fan ON" : "Switch clicked: fan OFF");
      sendState();
    }
  }
}

// ---------- Commands (from dashboard or Serial Monitor) ----------
void checkSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'h' || c == 'H') {
      forcedHot = true;
      raiseAlert("Heat warning triggered");
    } else if (c == 'c' || c == 'C') {
      forcedHot = false;
      clearAlert("Heat warning cleared");
    } else if (c == 's' || c == 'S') {
      sendState();   // dashboard asks for current state after connecting
    }
  }
}

// ---------- Setup ----------
void setup() {
  setFan(false);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  setFan(false);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(SWITCH_PIN, INPUT_PULLUP);
  delay(10);
  switchState = lastSwitchReading = digitalRead(SWITCH_PIN);  // start from real position

  Serial.begin(9600);
  while (!Serial && millis() < 3000) {}

  Wire.begin();
  // Wire.setClock(10000);  // uncomment if haptic wires are long and it acts flaky
  if (hapDrive.begin() && hapDrive.defaultMotor()) {
    hapDrive.enableFreqTrack(false);
    hapDrive.setOperationMode(DRO_MODE);
    hapticReady = true;
    Serial.println("Haptic driver found. Test buzz...");
    hapDrive.setVibrate(HAPTIC_STRENGTH);
    delay(300);
    hapDrive.setVibrate(0);
  } else {
    Serial.println("Haptic driver NOT found - check SDA/SCL/3.3V/GND wiring.");
  }

  airSensor.begin();
  globeSensor.begin();
  delay(2500);

  if (AUTO_ALERT && DEMO_MODE) {
    Serial.println("Measuring room (about 12 seconds)...");
    float total = 0;
    int good = 0;
    for (int i = 0; i < 5; i++) {
      float a, h, g;
      if (readAll(a, h, g)) { total += wbgtC(a, h, g); good++; }
      delay(2500);
    }
    if (good > 0) {
      float baseline = total / good;
      wbgtOn  = baseline + DEMO_RISE;
      wbgtOff = baseline + DEMO_RISE - 0.7;
      Serial.print("Auto alert at WBGT "); Serial.print(wbgtOn, 1); Serial.println(" C");
    }
  }
  Serial.println("Ready.");
  sendState();
}

// ---------- Main loop ----------
void loop() {
  checkSwitch();          // checked constantly so clicks feel instant
  checkSerial();          // 'h' = trigger, 'c' = clear, 's' = report state
  updateAlertPattern();   // runs the 3 pulses, then leaves LED on

  if (millis() - lastRead < READ_EVERY_MS) return;
  lastRead = millis();

  float airT, rh, globeT;
  if (!readAll(airT, rh, globeT)) {
    Serial.println("Sensor read failed - check DHT22 wiring.");
    return;
  }

  float wb   = wetBulbC(airT, rh);
  float wbgt = wbgtC(airT, rh, globeT);

  if (AUTO_ALERT) {
    if (!tooHot && wbgt >= wbgtOn) {
      raiseAlert("Too hot: alert ON");
    } else if (tooHot && !forcedHot && wbgt <= wbgtOff) {
      clearAlert("Cooled down: alert OFF");
    }
  }

  // DATA,airC,humidity,globeC,wetBulbC,wbgtC,alert,forced,fan
  Serial.print("DATA,");
  Serial.print(airT, 2);   Serial.print(",");
  Serial.print(rh, 1);     Serial.print(",");
  Serial.print(globeT, 2); Serial.print(",");
  Serial.print(wb, 2);     Serial.print(",");
  Serial.print(wbgt, 2);   Serial.print(",");
  Serial.print(tooHot ? 1 : 0);    Serial.print(",");
  Serial.print(forcedHot ? 1 : 0); Serial.print(",");
  Serial.println(fanOn ? 1 : 0);
}
