/*
  SMART TRAFFIC CONTROL SYSTEM
  Adaptive Density-Based Traffic Signal Control

  DEVELOPED BY: ALTAF ATTAR

  BOARD: Arduino Mega 2560

  2 IR sensors per road:
  Near sensor = near stop line
  Far sensor  = upstream approach

  Density:
  Occupancy       = 40%
  Queue duration  = 30%
  Vehicle arrivals= 30%

  Green time: 5 / 10 / 15 / 20 / 30 seconds
  Yellow time: 3 seconds
  All-red time: 500 milliseconds
  Buzzer: Near IR only when the road signal is RED
*/

#include <TM1637Display.h>

// ---------------- SENSOR PINS ----------------

// Near sensors
const byte nearIR[4] = {22, 24, 26, 28};

// Far sensors
const byte farIR[4] = {23, 25, 27, 29};

// ---------------- TRAFFIC LIGHT PINS ----------------

const byte redLED[4]    = {30, 33, 36, 39};
const byte yellowLED[4] = {31, 34, 37, 40};
const byte greenLED[4]  = {32, 35, 38, 41};

// ---------------- TM1637 DISPLAY PINS ----------------

TM1637Display display1(44, 45);
TM1637Display display2(42, 43);
TM1637Display display3(46, 47);
TM1637Display display4(48, 49);

TM1637Display* displays[4] = {
  &display1, &display2, &display3, &display4
};

// ---------------- BUZZER ----------------

const byte BUZZER_PIN = 50;

// ---------------- TIMING ----------------

const unsigned long YELLOW_TIME = 3000;
const unsigned long ALL_RED_TIME = 500;
const unsigned long CLEAR_TIME = 1000;

const unsigned long SAMPLE_INTERVAL = 1000;
const unsigned long DEBOUNCE_TIME = 50;

const unsigned long ARRIVAL_WINDOW = 30000;
const unsigned long MAX_QUEUE_DURATION = 10000;

const int MAX_GREEN_TIME = 30;
const int MIN_GREEN_TIME = 5;

// ---------------- SENSOR STATE ----------------

bool sensorState[8] = {false};
bool previousRaw[8] = {false};

unsigned long rawChangedAt[8] = {0};

// ---------------- OCCUPANCY HISTORY ----------------

const byte HISTORY_SIZE = 30;

byte occupancyHistory[4][HISTORY_SIZE] = {0};

byte historyIndex = 0;
byte validSamples = 0;

unsigned long lastSampleTime = 0;

// ---------------- QUEUE DURATION ----------------

unsigned long queueStart[4] = {0};

// ---------------- ARRIVAL HISTORY ----------------

const byte MAX_ARRIVALS = 20;

unsigned long arrivalTimes[4][MAX_ARRIVALS] = {0};

byte arrivalIndex[4] = {0};
byte arrivalCount[4] = {0};

// ---------------- TRAFFIC STATE ----------------

bool isGreen[4] = {false};
bool isRed[4] = {true, true, true, true};

bool waiting[4] = {false};
bool served[4] = {false};

unsigned long waitingSince[4] = {0};

byte currentRoad = 0;
byte rotatingStart = 0;

// ---------------- BUZZER ALERT ----------------
// Buzzer: Near IR detection only when that road signal is RED.

// ---------------- HELPER FUNCTIONS ----------------

bool detected(byte pin) {
  // Most LM393 IR modules are active LOW.
  return digitalRead(pin) == LOW;
}

void updateSensor(byte index, byte pin) {

  bool raw = detected(pin);

  if (raw != previousRaw[index]) {
    previousRaw[index] = raw;
    rawChangedAt[index] = millis();
  }

  if (millis() - rawChangedAt[index] >= DEBOUNCE_TIME) {
    sensorState[index] = raw;
  }
}

void recordArrival(byte road) {

  arrivalTimes[road][arrivalIndex[road]] = millis();

  arrivalIndex[road] =
    (arrivalIndex[road] + 1) % MAX_ARRIVALS;

  if (arrivalCount[road] < MAX_ARRIVALS) {
    arrivalCount[road]++;
  }
}

void monitorSensors() {

  static bool previousFar[4] = {false, false, false, false};

  for (byte road = 0; road < 4; road++) {

    byte nearIndex = road * 2;
    byte farIndex = nearIndex + 1;

    updateSensor(nearIndex, nearIR[road]);
    updateSensor(farIndex, farIR[road]);

    // Far IR is used only to count vehicle arrivals for density scoring.
    // It never activates the buzzer.
    if (sensorState[farIndex] && !previousFar[road]) {
      recordArrival(road);
    }

    previousFar[road] = sensorState[farIndex];
  }


  // Buzzer ON only if a NEAR IR sensor detects a vehicle on RED.
  // It switches OFF when the near sensor clears or the signal changes.
  bool buzzerAlert = false;


  for (byte road = 0; road < 4; road++) {
    byte nearIndex = road * 2;


    if (sensorState[nearIndex] && isRed[road]) {
      buzzerAlert = true;
    }
  }


  digitalWrite(BUZZER_PIN, buzzerAlert ? HIGH : LOW);
}

// ---------------- QUEUE MONITORING ----------------

void updateWaitingStatus() {

  for (byte road = 0; road < 4; road++) {

    bool occupied =
      sensorState[road * 2] ||
      sensorState[road * 2 + 1];

    if (occupied) {

      if (!waiting[road]) {
        waiting[road] = true;
        waitingSince[road] = millis();
        served[road] = false;
      }

      if (queueStart[road] == 0) {
        queueStart[road] = millis();
      }

    } else {

      waiting[road] = false;
      queueStart[road] = 0;
      served[road] = false;
    }
  }
}

// ---------------- OCCUPANCY SCORE ----------------

void takeOccupancySample() {

  if (millis() - lastSampleTime < SAMPLE_INTERVAL) {
    return;
  }

  lastSampleTime = millis();

  for (byte road = 0; road < 4; road++) {

    byte count = 0;

    if (sensorState[road * 2]) count++;
    if (sensorState[road * 2 + 1]) count++;

    occupancyHistory[road][historyIndex] =
      count * 50;
  }

  historyIndex = (historyIndex + 1) % HISTORY_SIZE;

  if (validSamples < HISTORY_SIZE) {
    validSamples++;
  }
}

int getOccupancyScore(byte road) {

  if (validSamples == 0) return 0;

  unsigned int total = 0;

  for (byte i = 0; i < validSamples; i++) {
    total += occupancyHistory[road][i];
  }

  return total / validSamples;
}

// ---------------- QUEUE DURATION SCORE ----------------

int getDurationScore(byte road) {

  if (queueStart[road] == 0) return 0;

  unsigned long duration =
    millis() - queueStart[road];

  if (duration > MAX_QUEUE_DURATION) {
    duration = MAX_QUEUE_DURATION;
  }

  return (duration * 100) / MAX_QUEUE_DURATION;
}

// ---------------- ARRIVAL SCORE ----------------

byte getArrivalCount(byte road) {

  byte count = 0;

  for (byte i = 0; i < arrivalCount[road]; i++) {

    if (millis() - arrivalTimes[road][i] <= ARRIVAL_WINDOW) {
      count++;
    }
  }

  return count;
}

int getArrivalScore(byte road) {

  byte arrivals = getArrivalCount(road);

  int score = arrivals * 20;

  if (score > 100) score = 100;

  return score;
}

// ---------------- FINAL DENSITY SCORE ----------------

int calculateDensityScore(byte road) {

  int occupancy = getOccupancyScore(road);
  int duration = getDurationScore(road);
  int arrivals = getArrivalScore(road);

  int score =
    (occupancy * 40 +
     duration * 30 +
     arrivals * 30) / 100;

  return constrain(score, 0, 100);
}

// ---------------- GREEN TIME ----------------

int calculateGreenTime(int score) {

  if (score <= 0)  return 0;
  if (score <= 15) return 5;
  if (score <= 30) return 10;
  if (score <= 50) return 15;
  if (score <= 70) return 20;
  return 30;
}

// ---------------- TRAFFIC LIGHT CONTROL ----------------

void allRed() {

  for (byte road = 0; road < 4; road++) {

    digitalWrite(redLED[road], HIGH);
    digitalWrite(yellowLED[road], LOW);
    digitalWrite(greenLED[road], LOW);

    isGreen[road] = false;
    isRed[road] = true;

    displays[road]->clear();
  }
}

void setGreen(byte road) {

  allRed();

  digitalWrite(redLED[road], LOW);
  digitalWrite(greenLED[road], HIGH);

  isGreen[road] = true;
  isRed[road] = false;

  currentRoad = road;
}

void setYellow(byte road) {

  digitalWrite(greenLED[road], LOW);
  digitalWrite(yellowLED[road], HIGH);

  isGreen[road] = false;
  isRed[road] = false;
}

void showCountdown(byte road, int seconds) {

  displays[road]->showNumberDec(seconds, true);
}

// ---------------- SERIAL DEBUG ----------------
void printRoadScores(byte road) {
  Serial.print("ROAD "); Serial.print(road + 1);
  Serial.print(" | Occupancy="); Serial.print(getOccupancyScore(road));
  Serial.print("% | Queue="); Serial.print(getDurationScore(road));
  Serial.print("% | Arrivals="); Serial.print(getArrivalScore(road));
  Serial.print("% | Final score="); Serial.print(calculateDensityScore(road));
  Serial.print("% | Green="); Serial.print(calculateGreenTime(calculateDensityScore(road)));
  Serial.println(" sec");
}

// ---------------- FAIR ROAD SELECTION ----------------

byte selectNextRoad() {

  int bestScore = -1;
  byte selected = 255;

  // First serve each waiting road once per round.
  for (byte offset = 0; offset < 4; offset++) {

    byte road = (rotatingStart + offset) % 4;

    if (!waiting[road] || served[road]) continue;

    int score = calculateDensityScore(road);

    if (score > bestScore) {
      bestScore = score;
      selected = road;
    }
  }

  // Start another round if waiting roads were already served.
  if (selected == 255) {

    bool anyWaiting = false;

    for (byte road = 0; road < 4; road++) {
      if (waiting[road]) {
        served[road] = false;
        anyWaiting = true;
      }
    }

    if (!anyWaiting) return 255;

    return selectNextRoad();
  }

  rotatingStart = (selected + 1) % 4;

  return selected;
}

// ---------------- GREEN PHASE ----------------

void runGreenPhase(byte road) {

  int initialScore = calculateDensityScore(road);

  int greenTime = calculateGreenTime(initialScore);

  if (greenTime == 0) return;

  unsigned long greenStart = millis();

  unsigned long targetTime =
    greenStart + (unsigned long)greenTime * 1000;

  unsigned long clearStart = 0;

  Serial.println();
  printRoadScores(road);

  setGreen(road);

  while (millis() < targetTime) {

    monitorSensors();
    updateWaitingStatus();
    takeOccupancySample();

    bool occupied =
      sensorState[road * 2] ||
      sensorState[road * 2 + 1];

    // End early only if both sensors stay clear.
    if (!occupied) {

      if (clearStart == 0) {
        clearStart = millis();
      }

      if (millis() - clearStart >= CLEAR_TIME) {
        break;
      }

    } else {
      clearStart = 0;
    }

    // Extend green time if density rises.
    int newScore = calculateDensityScore(road);

    int newGreenTime = calculateGreenTime(newScore);

    unsigned long newTarget =
      greenStart + (unsigned long)newGreenTime * 1000;

    if (newTarget > targetTime) {
      targetTime = newTarget;

      unsigned long maxTarget =
        greenStart + (unsigned long)MAX_GREEN_TIME * 1000;

      if (targetTime > maxTarget) {
        targetTime = maxTarget;
      }
    }

    int remaining =
      (targetTime > millis())
      ? (targetTime - millis() + 999) / 1000
      : 0;

    showCountdown(road, remaining);

    delay(50);
  }

  setYellow(road);

  unsigned long yellowStart = millis();

  while (millis() - yellowStart < YELLOW_TIME) {

    monitorSensors();
    updateWaitingStatus();

    int remaining =
      (YELLOW_TIME - (millis() - yellowStart) + 999) / 1000;

    showCountdown(road, remaining);

    delay(50);
  }

  digitalWrite(yellowLED[road], LOW);

  allRed();

  delay(ALL_RED_TIME);

  served[road] = true;
}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(9600);

  for (byte road = 0; road < 4; road++) {

    pinMode(nearIR[road], INPUT);
    pinMode(farIR[road], INPUT);

    pinMode(redLED[road], OUTPUT);
    pinMode(yellowLED[road], OUTPUT);
    pinMode(greenLED[road], OUTPUT);

    displays[road]->setBrightness(7);
    displays[road]->clear();
  }

  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);

  allRed();

  Serial.println("SMART TRAFFIC CONTROL SYSTEM");
  Serial.println("DEVELOPED BY: ALTAF ATTAR");
  Serial.println("Adaptive Density Control Started");
}

// ---------------- MAIN LOOP ----------------

void loop() {

  monitorSensors();
  updateWaitingStatus();
  takeOccupancySample();

  byte selectedRoad = selectNextRoad();

  if (selectedRoad == 255) {

    allRed();

    delay(100);

    return;
  }

  Serial.print("SELECTED ROAD: ");
  Serial.println(selectedRoad + 1);
  printRoadScores(selectedRoad);

  runGreenPhase(selectedRoad);
}