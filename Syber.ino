#include <Wire.h>
#include <Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// =====================================================================
// 1. PINS
// =====================================================================
// Front left leg
const int FL_PUMP_E    = 6;    // driver E2 (PWM)
const int FL_PUMP_M    = 5;    // driver M2
const int FL_VALVE_IN  = A0;   // valve on pump inlet
const int FL_VALVE_OUT = A1;   // valve on pump outlet
const int FL_SERVO     = 11;

// Front right leg
const int FR_PUMP_E    = 3;    // driver E1 (PWM)
const int FR_PUMP_M    = 4;    // driver M1
const int FR_VALVE_IN  = A2;   // valve on pump inlet
const int FR_VALVE_OUT = A3;   // valve on pump outlet
const int FR_SERVO     = 10;

// Ultrasonic sensors (HC-SR04)
const int LEFT_TRIG  = 8;
const int LEFT_ECHO  = 9;
const int FRONT_TRIG = 12;
const int FRONT_ECHO = 13;
const int RIGHT_TRIG = 1;
const int RIGHT_ECHO = 2;

const int NUM_SENSORS = 3;
const int trigPins[NUM_SENSORS] = {LEFT_TRIG, FRONT_TRIG, RIGHT_TRIG};
const int echoPins[NUM_SENSORS] = {LEFT_ECHO, FRONT_ECHO, RIGHT_ECHO};
const char* SENSOR_NAMES[NUM_SENSORS] = {"LEFT", "FRONT", "RIGHT"};
const int S_LEFT = 0, S_FRONT = 1, S_RIGHT = 2;   // use these as distances[S_FRONT]

// Eyes: left on SDA/SCL (Wire), right on Qwiic (Wire1), both at 0x3C
const int EYES_ADDR = 0x3C;

// =====================================================================
// 2. SETTINGS
// =====================================================================
// ----- previously walking (used by future moods) -----
const int PUMP_SPEED = 185;
const unsigned long INFLATE_TIME     = 1500;
const unsigned long IDLE_TIME        = 500;
const unsigned long DEFLATE_TIME     = 1500;
const unsigned long MOVE_TIME        = 1500;  // servo, one direction
const unsigned long STOP_TIME        = 500;   // servo pause at each end
const unsigned long RIGHT_LEG_OFFSET = 2000;  // 0 = together, 2000 = alternate

// ----- twitch -----
const int TWITCH_ANGLE = 10;                  // degrees
const unsigned long TWITCH_TIME = 80;         // ms out, same back

// ----- eye shape -----
const int W = 128;
const int H = 64;
const int EYE_W = 60;
const int EYE_H = 40;
const int EYE_R = 12;
const int BLINK_STEP = 8;

// ----- three-dot pupils -----
const int DOT_RADIUS  = 3;
const int DOT_SPACING = 6;

// ----- happy eyes -----
const int HAPPY_CUT = 18;                     // how much of the eye bottom is cut away (bigger = thicker arch)
const int HAPPY_BOB = 6;                      // how far the eyes bounce up/down (px)
const int HAPPY_BOB_STEP = 2;                 // px per bounce frame
const unsigned long HAPPY_BOB_INTERVAL = 100; // ms between bounce frames

// ----- eye movement -----
const int GAZE_X = 25;
const int GAZE_Y = 12;
const int GAZE_SPEED = 5;

// ----- eye timing -----
const unsigned long GAZE_INTERVAL  = 5000;    // new look direction every 5 s
const unsigned long MOVE_INTERVAL  = 5;
const unsigned long BLINK_INTERVAL = 15;
const unsigned long BLINK_HOLD     = 60;
const unsigned long BLINK_MIN      = 2000;
const unsigned long BLINK_MAX      = 5000;

// ----- sensors -----
const unsigned long SENSOR_INTERVAL = 60;     // ms between readings (one sensor at a time)
const unsigned long ECHO_TIMEOUT    = 25000;  // us. No echo = nothing in range
const bool PRINT_DISTANCES = true;            // print all three after each round

// ----- moods -----
const unsigned long MOOD_CONFIRM_TIME = 500;  // a new mood must hold this long before switching

// =====================================================================
// 3. TYPES (leave as is)
// =====================================================================
enum Mood { NEUTRAL, HAPPY, MOOD_3, MOOD_4, MOOD_5, MOOD_6, MOOD_7, MOOD_8, NUM_MOODS };
const char* MOOD_NAMES[NUM_MOODS] = {
  "NEUTRAL", "HAPPY", "MOOD_3", "MOOD_4", "MOOD_5", "MOOD_6", "MOOD_7", "MOOD_8"
};

enum EyeStyle { EYES_NEUTRAL, EYES_HAPPY };   // add new eye styles here

enum LegAction   { LEG_REST, LEG_WALK, LEG_TWITCH };
enum PneuState   { INFLATE, IDLE_AFTER_INFLATE, DEFLATE, IDLE_AFTER_DEFLATE };
enum ServoState  { MOVE_TO_B, STOP_AT_B, MOVE_TO_A, STOP_AT_A };
enum TwitchState { TWITCH_OUT, TWITCH_BACK };
enum PneuMode    { PNEU_SEALED, PNEU_CYCLE };

struct Leg {
  // settings
  int pinE, pinM, valveIn, valveOut, servoPin;
  int angleA, angleB;          // walking range
  bool reverseServo;           // true = walking starts at angleB
  bool reversePneu;            // true = walking starts with deflate
  int restAngle;               // where the leg sits when resting
  int forwardDir;              // +1 or -1: which way is "forward" for this leg
  Servo* servo;
  // running state (filled in automatically)
  LegAction action;
  bool walkStarted;
  unsigned long walkDelay, actionStart;
  PneuState pState;   unsigned long pStart;
  ServoState sState;  unsigned long sStart;
  TwitchState tState; unsigned long tStart, tTime;
  PneuMode pneuMode;
  unsigned long pInflate, pIdle, pDeflate;
  int lastAngle;
};

Servo servoFL, servoFR;

Leg frontLeft = {
  FL_PUMP_E, FL_PUMP_M, FL_VALVE_IN, FL_VALVE_OUT, FL_SERVO,
  0, 55,          // angleA, angleB
  true, false,    // reverseServo, reversePneu
  55,             // restAngle
  -1,             // forwardDir (left leg: forward = smaller angle)
  &servoFL
};

Leg frontRight = {
  FR_PUMP_E, FR_PUMP_M, FR_VALVE_IN, FR_VALVE_OUT, FR_SERVO,
  10, 65,         // angleA, angleB
  false, false,   // reverseServo, reversePneu
  10,             // restAngle
  +1,             // forwardDir (right leg is mirrored: forward = bigger angle)
  &servoFR
};

// =====================================================================
// 4. SENSORS
// =====================================================================
float distances[NUM_SENSORS] = {-1, -1, -1};   // -1 = no echo (nothing in range)
int currentSensor = 0;
unsigned long lastSensor = 0;

float readDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long duration = pulseIn(echo, HIGH, ECHO_TIMEOUT);
  if (duration == 0) return -1;
  return duration * 0.0343 / 2.0;
}

void printDistance(float distance) {
  if (distance < 0) {
    Serial.print("No echo");
  } else {
    Serial.print(distance, 1);
    Serial.print(" cm");
  }
}

void printDistances() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (i > 0) Serial.print(" | ");
    Serial.print(SENSOR_NAMES[i]);
    Serial.print(": ");
    printDistance(distances[i]);
  }
  Serial.println();
}

void setupSensors() {
  for (int i = 0; i < NUM_SENSORS; i++) {
    pinMode(trigPins[i], OUTPUT);
    pinMode(echoPins[i], INPUT);
    digitalWrite(trigPins[i], LOW);
  }
}

// reads one sensor at a time so the echoes don't interfere
void updateSensors() {
  if (millis() - lastSensor < SENSOR_INTERVAL) return;
  lastSensor = millis();
  distances[currentSensor] = readDistance(trigPins[currentSensor], echoPins[currentSensor]);
  currentSensor++;
  if (currentSensor >= NUM_SENSORS) {
    currentSensor = 0;
    if (PRINT_DISTANCES) printDistances();
  }
}

// ----- helpers for mood conditions -----
// "No echo" counts as far away
bool sensorFurtherThan(int i, float cm) {
  return distances[i] < 0 || distances[i] > cm;
}

bool allSensorsAbove(float cm) {
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (!sensorFurtherThan(i, cm)) return false;
  }
  return true;
}

// closest object in cm, or -1 if nothing detected by any sensor
float closestDistance() {
  float c = -1;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (distances[i] >= 0 && (c < 0 || distances[i] < c)) c = distances[i];
  }
  return c;
}

// =====================================================================
// 5. EYES
// =====================================================================
Adafruit_SSD1306 eyeL(W, H, &Wire,  -1);
Adafruit_SSD1306 eyeR(W, H, &Wire1, -1);

EyeStyle eyeStyle = EYES_NEUTRAL;

int eyeX = 0, eyeY = 0;
int targetX = 0, targetY = 0;
int eyeHeight = EYE_H;
int blinkState = 0;          // 0 open, 1 closing, 2 closed, 3 opening
bool redraw = false;

int happyBob = 0;            // happy eyes bounce offset
int happyBobDir = 1;
unsigned long lastHappyFrame = 0;

unsigned long lastGaze = 0;
unsigned long lastMove = 0;
unsigned long lastBlinkFrame = 0;
unsigned long nextBlink = 0;

// ----- drawing -----
void drawNeutralEye(Adafruit_SSD1306 &d, int h) {
  if (h < 4) h = 4;
  int r = min(EYE_R, h / 2);
  int cx = W / 2 + eyeX;
  int cy = H / 2 + eyeY;
  d.clearDisplay();
  d.fillRoundRect(cx - EYE_W / 2, cy - h / 2, EYE_W, h, r, SSD1306_WHITE);
  if (h > 12) {
    d.fillCircle(cx - DOT_SPACING, cy - DOT_SPACING, DOT_RADIUS, SSD1306_BLACK);
    d.fillCircle(cx + DOT_SPACING, cy - DOT_SPACING, DOT_RADIUS, SSD1306_BLACK);
    d.fillCircle(cx,               cy + DOT_SPACING, DOT_RADIUS, SSD1306_BLACK);
  }
  d.display();
}

// smiling "^ ^" arch: a white eye with its bottom carved away
void drawHappyEye(Adafruit_SSD1306 &d) {
  int cx = W / 2;
  int cy = H / 2 + happyBob;
  int top = cy - EYE_H / 2;
  d.clearDisplay();
  d.fillRoundRect(cx - EYE_W / 2, top, EYE_W, EYE_H, EYE_R, SSD1306_WHITE);
  d.fillRoundRect(cx - EYE_W / 2 - 4, top + HAPPY_CUT, EYE_W + 8, EYE_H, EYE_R, SSD1306_BLACK);
  d.display();
}

void drawBoth() {
  switch (eyeStyle) {
    case EYES_NEUTRAL:
      drawNeutralEye(eyeL, eyeHeight);
      drawNeutralEye(eyeR, eyeHeight);
      break;
    case EYES_HAPPY:
      drawHappyEye(eyeL);
      drawHappyEye(eyeR);
      break;
    // add new eye styles here
  }
}

// ----- gaze -----
void randomGaze() {
  int newX, newY;
  do {
    newX = random(-1, 2) * GAZE_X;
    newY = random(-1, 2) * GAZE_Y;
  } while (newX == targetX && newY == targetY);
  targetX = newX;
  targetY = newY;
}

void moveEyes() {
  if (eyeX < targetX)      eyeX = min(eyeX + GAZE_SPEED, targetX);
  else if (eyeX > targetX) eyeX = max(eyeX - GAZE_SPEED, targetX);
  if (eyeY < targetY)      eyeY = min(eyeY + GAZE_SPEED, targetY);
  else if (eyeY > targetY) eyeY = max(eyeY - GAZE_SPEED, targetY);
  redraw = true;
}

// ----- blinking -----
void updateBlink() {
  unsigned long now = millis();
  if (blinkState == 0) {
    if ((long)(now - nextBlink) >= 0) {
      blinkState = 1;
      lastBlinkFrame = now;
    }
  } else if (blinkState == 1) {               // closing
    if (now - lastBlinkFrame >= BLINK_INTERVAL) {
      lastBlinkFrame = now;
      eyeHeight -= BLINK_STEP;
      if (eyeHeight <= 4) {
        eyeHeight = 4;
        blinkState = 2;
      }
      redraw = true;
    }
  } else if (blinkState == 2) {               // held closed
    if (now - lastBlinkFrame >= BLINK_HOLD) {
      blinkState = 3;
      lastBlinkFrame = now;
    }
  } else if (blinkState == 3) {               // opening
    if (now - lastBlinkFrame >= BLINK_INTERVAL) {
      lastBlinkFrame = now;
      eyeHeight += BLINK_STEP;
      if (eyeHeight >= EYE_H) {
        eyeHeight = EYE_H;
        blinkState = 0;
        nextBlink = now + random(BLINK_MIN, BLINK_MAX);
      }
      redraw = true;
    }
  }
}

// ----- control -----
void setupEyes() {
  Wire.begin();
  Wire.setClock(400000);
  Wire1.begin();
  Wire1.setClock(400000);
  if (!eyeL.begin(SSD1306_SWITCHCAPVCC, EYES_ADDR, true, false)) {
    Serial.println("Left OLED initialization failed");
  }
  if (!eyeR.begin(SSD1306_SWITCHCAPVCC, EYES_ADDR, true, false)) {
    Serial.println("Right OLED initialization failed");
  }
}

void setEyeStyle(EyeStyle s) {
  eyeStyle = s;
  eyeX = eyeY = targetX = targetY = 0;
  eyeHeight = EYE_H;
  blinkState = 0;
  happyBob = 0;
  happyBobDir = 1;
  lastHappyFrame = millis();
  lastGaze = millis();
  nextBlink = millis() + random(BLINK_MIN, BLINK_MAX);
  drawBoth();
}

void updateEyes() {
  unsigned long now = millis();

  switch (eyeStyle) {
    case EYES_NEUTRAL:
      if (now - lastGaze >= GAZE_INTERVAL) {
        lastGaze = now;
        randomGaze();
      }
      if (now - lastMove >= MOVE_INTERVAL) {
        lastMove = now;
        if (eyeX != targetX || eyeY != targetY) moveEyes();
      }
      updateBlink();
      break;

    case EYES_HAPPY:                          // gentle up-down bounce
      if (now - lastHappyFrame >= HAPPY_BOB_INTERVAL) {
        lastHappyFrame = now;
        happyBob += happyBobDir * HAPPY_BOB_STEP;
        if (happyBob >= HAPPY_BOB || happyBob <= -HAPPY_BOB) happyBobDir = -happyBobDir;
        redraw = true;
      }
      break;
    // add new eye styles here
  }

  if (redraw) {
    drawBoth();
    redraw = false;
  }
}

// =====================================================================
// 6. LEGS
// =====================================================================
// ----- pump + valves -----
void pneuInflate(Leg& L) {
  digitalWrite(L.valveIn, LOW);    // inlet draws from open air (#1)
  digitalWrite(L.valveOut, HIGH);  // outlet pushes into actuator (#2)
  analogWrite(L.pinE, PUMP_SPEED);
}

void pneuDeflate(Leg& L) {
  digitalWrite(L.valveIn, HIGH);   // inlet draws from actuator (#2)
  digitalWrite(L.valveOut, LOW);   // outlet vents to open air (#1)
  analogWrite(L.pinE, PUMP_SPEED);
}

void pneuIdle(Leg& L) {
  analogWrite(L.pinE, 0);
  digitalWrite(L.valveIn, LOW);    // both #2 closed -> actuator sealed
  digitalWrite(L.valveOut, LOW);
}

// ----- servo -----
void writeAngle(Leg& L, int a) {
  if (a != L.lastAngle) {
    L.servo->write(a);
    L.lastAngle = a;
  }
}

// ----- walking internals (used by the actions below) -----
void enterPneu(Leg& L, PneuState s) {
  L.pState = s;
  L.pStart = millis();
  switch (s) {
    case INFLATE:            pneuInflate(L); break;
    case IDLE_AFTER_INFLATE: pneuIdle(L);    break;
    case DEFLATE:            pneuDeflate(L); break;
    case IDLE_AFTER_DEFLATE: pneuIdle(L);    break;
  }
}

// ----- actions you can call from moods -----
// PUMP: keep the actuator sealed (pump off, valves closed)
void legPneuSeal(Leg& L) {
  L.pneuMode = PNEU_SEALED;
  pneuIdle(L);
}

// PUMP: loop inflate -> idle -> deflate -> idle (times in ms)
void legPneuCycle(Leg& L, unsigned long inflateMs, unsigned long idleMs,
                  unsigned long deflateMs, bool startWithDeflate) {
  L.pInflate = inflateMs;
  L.pIdle    = idleMs;
  L.pDeflate = deflateMs;
  L.pneuMode = PNEU_CYCLE;
  enterPneu(L, startWithDeflate ? DEFLATE : INFLATE);
}

// SERVO + PUMP: leg to rest position, actuator sealed
void legRest(Leg& L) {
  L.action = LEG_REST;
  legPneuSeal(L);
  writeAngle(L, L.restAngle);
}

// SERVO: quick flick forward and back (does not touch the pump)
void legTwitch(Leg& L, int angle, unsigned long timeMs) {
  if (L.action == LEG_TWITCH) return;          // already twitching
  L.action = LEG_TWITCH;
  L.tState = TWITCH_OUT;
  L.tStart = millis();
  L.tTime  = timeMs;
  writeAngle(L, L.restAngle + L.forwardDir * angle);
}

// SERVO + PUMP: walking cycle (starts after startDelay ms)
void legWalk(Leg& L, unsigned long startDelay) {
  L.action = LEG_WALK;
  L.walkStarted = false;
  L.walkDelay = startDelay;
  L.actionStart = millis();
  legPneuSeal(L);
  writeAngle(L, L.reverseServo ? L.angleB : L.angleA);
}

void startWalking() {
  legWalk(frontLeft, 0);
  legWalk(frontRight, RIGHT_LEG_OFFSET);
}

void stopWalking() {
  legRest(frontLeft);
  legRest(frontRight);
}

// ----- pump cycle internals -----
void updatePneu(Leg& L) {
  unsigned long elapsed = millis() - L.pStart;
  switch (L.pState) {
    case INFLATE:
      if (elapsed >= L.pInflate) enterPneu(L, IDLE_AFTER_INFLATE);
      break;
    case IDLE_AFTER_INFLATE:
      if (elapsed >= L.pIdle) enterPneu(L, DEFLATE);
      break;
    case DEFLATE:
      if (elapsed >= L.pDeflate) enterPneu(L, IDLE_AFTER_DEFLATE);
      break;
    case IDLE_AFTER_DEFLATE:
      if (elapsed >= L.pIdle) enterPneu(L, INFLATE);
      break;
  }
}

void enterServo(Leg& L, ServoState s) {
  L.sState = s;
  L.sStart = millis();
}

void updateWalkServo(Leg& L) {
  unsigned long elapsed = millis() - L.sStart;
  int span = L.angleB - L.angleA;
  switch (L.sState) {
    case MOVE_TO_B:
      if (elapsed >= MOVE_TIME) {
        writeAngle(L, L.angleB);
        enterServo(L, STOP_AT_B);
      } else {
        writeAngle(L, L.angleA + (long)span * elapsed / MOVE_TIME);
      }
      break;
    case STOP_AT_B:
      if (elapsed >= STOP_TIME) enterServo(L, MOVE_TO_A);
      break;
    case MOVE_TO_A:
      if (elapsed >= MOVE_TIME) {
        writeAngle(L, L.angleA);
        enterServo(L, STOP_AT_A);
      } else {
        writeAngle(L, L.angleB - (long)span * elapsed / MOVE_TIME);
      }
      break;
    case STOP_AT_A:
      if (elapsed >= STOP_TIME) enterServo(L, MOVE_TO_B);
      break;
  }
}

void updateLeg(Leg& L) {
  unsigned long now = millis();

  // ----- servo -----
  switch (L.action) {
    case LEG_REST:
      break;

    case LEG_TWITCH:
      if (L.tState == TWITCH_OUT && now - L.tStart >= L.tTime) {
        writeAngle(L, L.restAngle);              // snap back
        L.tState = TWITCH_BACK;
        L.tStart = now;
      } else if (L.tState == TWITCH_BACK && now - L.tStart >= L.tTime) {
        L.action = LEG_REST;                     // twitch finished (pump keeps doing its own thing)
      }
      break;

    case LEG_WALK:
      if (!L.walkStarted) {
        if (now - L.actionStart < L.walkDelay) break;   // waiting for its turn
        L.walkStarted = true;
        enterServo(L, L.reverseServo ? MOVE_TO_A : MOVE_TO_B);
        legPneuCycle(L, INFLATE_TIME, IDLE_TIME, DEFLATE_TIME, L.reversePneu);
      }
      updateWalkServo(L);
      break;
  }

  // ----- pump -----
  if (L.pneuMode == PNEU_CYCLE) updatePneu(L);
}

void setupLeg(Leg& L) {
  pinMode(L.pinE, OUTPUT);
  pinMode(L.pinM, OUTPUT);
  pinMode(L.valveIn, OUTPUT);
  pinMode(L.valveOut, OUTPUT);
  digitalWrite(L.pinM, HIGH);          // pump direction
  L.servo->attach(L.servoPin);
  L.lastAngle = -1;
  legRest(L);
}

// =====================================================================
// 7. MOODS
// =====================================================================

// ---------------------------------------------------------------------
// NEUTRAL
// Nobody around: eyes look around and blink, legs twitch now and then.
// ---------------------------------------------------------------------
const float NEUTRAL_MIN_CM = 50;                        // everyone further than this
const unsigned long NEUTRAL_TWITCH_WAITS[] = {5000, 15000, 30000};
const int NEUTRAL_TWITCH_CHOICES = 3;

unsigned long neutralTwitchTimer = 0;
unsigned long neutralTwitchWait  = 0;

void neutralScheduleTwitch() {
  neutralTwitchTimer = millis();
  neutralTwitchWait = NEUTRAL_TWITCH_WAITS[random(NEUTRAL_TWITCH_CHOICES)];
}

bool neutralConditions() {
  return allSensorsAbove(NEUTRAL_MIN_CM);
}

void neutralEnter() {
  setEyeStyle(EYES_NEUTRAL);
  stopWalking();
  neutralScheduleTwitch();
}

void neutralUpdate() {
  if (millis() - neutralTwitchTimer >= neutralTwitchWait) {
    if (random(2) == 0) legTwitch(frontLeft,  TWITCH_ANGLE, TWITCH_TIME);   // pick a random leg
    else                legTwitch(frontRight, TWITCH_ANGLE, TWITCH_TIME);
    neutralScheduleTwitch();
  }
}

// ---------------------------------------------------------------------
// HAPPY
// Someone close in front: bouncing happy eyes, legs twitch fast
// alternately, both actuators pump in and out.
// ---------------------------------------------------------------------
const float HAPPY_FRONT_CM = 30;                 // front sensor at or below this
const int HAPPY_TWITCH_ANGLE = 20;               // degrees
const unsigned long HAPPY_TWITCH_TIME  = 40;     // ms out, same back
const unsigned long HAPPY_TWITCH_EVERY = 100;    // ms between twitches (legs take turns)
const unsigned long HAPPY_INFLATE_TIME = 3000;
const unsigned long HAPPY_DEFLATE_TIME = 3000;

unsigned long happyTwitchTimer = 0;
bool happyLeftNext = true;

bool happyConditions() {
  float d = distances[S_FRONT];
  return d >= 0 && d <= HAPPY_FRONT_CM;          // "No echo" (-1) does not count
}

void happyEnter() {
  setEyeStyle(EYES_HAPPY);
  stopWalking();
  legPneuCycle(frontLeft,  HAPPY_INFLATE_TIME, 0, HAPPY_DEFLATE_TIME, false);
  legPneuCycle(frontRight, HAPPY_INFLATE_TIME, 0, HAPPY_DEFLATE_TIME, false);
  happyTwitchTimer = millis();
  happyLeftNext = true;
}

void happyUpdate() {
  if (millis() - happyTwitchTimer >= HAPPY_TWITCH_EVERY) {
    happyTwitchTimer = millis();
    Leg& L = happyLeftNext ? frontLeft : frontRight;
    legTwitch(L, HAPPY_TWITCH_ANGLE, HAPPY_TWITCH_TIME);
    happyLeftNext = !happyLeftNext;
  }
}

// ---------------------------------------------------------------------
// MOOD_3
// ---------------------------------------------------------------------
bool mood3Conditions() { return false; }
void mood3Enter()      { }
void mood3Update()     { }

// ---------------------------------------------------------------------
// MOOD_4
// ---------------------------------------------------------------------
bool mood4Conditions() { return false; }
void mood4Enter()      { }
void mood4Update()     { }

// ---------------------------------------------------------------------
// MOOD_5
// ---------------------------------------------------------------------
bool mood5Conditions() { return false; }
void mood5Enter()      { }
void mood5Update()     { }

// ---------------------------------------------------------------------
// MOOD_6
// ---------------------------------------------------------------------
bool mood6Conditions() { return false; }
void mood6Enter()      { }
void mood6Update()     { }

// ---------------------------------------------------------------------
// MOOD_7
// ---------------------------------------------------------------------
bool mood7Conditions() { return false; }
void mood7Enter()      { }
void mood7Update()     { }

// ---------------------------------------------------------------------
// MOOD_8
// ---------------------------------------------------------------------
bool mood8Conditions() { return false; }
void mood8Enter()      { }
void mood8Update()     { }

// =====================================================================
// 8. MOOD MANAGER
// =====================================================================
// Checked top to bottom: the first mood whose conditions are true wins.
// Put the most important / most specific moods first.
const Mood MOOD_PRIORITY[NUM_MOODS] = {
  MOOD_8, MOOD_7, MOOD_6, MOOD_5, MOOD_4, MOOD_3, HAPPY, NEUTRAL
};

bool moodConditions(Mood m) {
  switch (m) {
    case NEUTRAL: return neutralConditions();
    case HAPPY:   return happyConditions();
    case MOOD_3:  return mood3Conditions();
    case MOOD_4:  return mood4Conditions();
    case MOOD_5:  return mood5Conditions();
    case MOOD_6:  return mood6Conditions();
    case MOOD_7:  return mood7Conditions();
    case MOOD_8:  return mood8Conditions();
    default:      return false;
  }
}

void moodEnter(Mood m) {
  switch (m) {
    case NEUTRAL: neutralEnter(); break;
    case HAPPY:   happyEnter();   break;
    case MOOD_3:  mood3Enter();   break;
    case MOOD_4:  mood4Enter();   break;
    case MOOD_5:  mood5Enter();   break;
    case MOOD_6:  mood6Enter();   break;
    case MOOD_7:  mood7Enter();   break;
    case MOOD_8:  mood8Enter();   break;
    default: break;
  }
}

void moodUpdate(Mood m) {
  switch (m) {
    case NEUTRAL: neutralUpdate(); break;
    case HAPPY:   happyUpdate();   break;
    case MOOD_3:  mood3Update();   break;
    case MOOD_4:  mood4Update();   break;
    case MOOD_5:  mood5Update();   break;
    case MOOD_6:  mood6Update();   break;
    case MOOD_7:  mood7Update();   break;
    case MOOD_8:  mood8Update();   break;
    default: break;
  }
}

Mood currentMood   = NEUTRAL;
Mood candidateMood = NEUTRAL;
unsigned long candidateSince = 0;

// if no mood's conditions are true, the robot stays in its current mood
Mood pickMood() {
  for (int i = 0; i < NUM_MOODS; i++) {
    if (moodConditions(MOOD_PRIORITY[i])) return MOOD_PRIORITY[i];
  }
  return currentMood;
}

void changeMood(Mood m) {
  currentMood = m;
  candidateMood = m;
  Serial.print(">> Mood: ");
  Serial.println(MOOD_NAMES[m]);
  moodEnter(m);
}

void updateMood() {
  Mood wanted = pickMood();
  if (wanted != candidateMood) {        // something new wants to take over
    candidateMood = wanted;
    candidateSince = millis();
  }
  if (candidateMood != currentMood && millis() - candidateSince >= MOOD_CONFIRM_TIME) {
    changeMood(candidateMood);          // held long enough -> switch
  }
  moodUpdate(currentMood);
}

// =====================================================================
// 9. MAIN
// =====================================================================
void setup() {
  Serial.begin(115200);
  setupSensors();
  setupEyes();
  setupLeg(frontLeft);
  setupLeg(frontRight);
  randomSeed(micros());
  changeMood(NEUTRAL);
}

void loop() {
  updateSensors();
  updateMood();
  updateEyes();
  updateLeg(frontLeft);
  updateLeg(frontRight);
}