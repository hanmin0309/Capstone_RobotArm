#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SoftwareSerial.h>
#include <math.h>

/*
────────────────────────────────────────────────────
[로봇팔 통합 제어기]
- MIT App 수동 제어: s1xxx ~ s6xxx
- SORT:x -> 객체 분류 (1~6)
- START  -> 시작/홈 이동
- STOP   -> 비상 정지
- CALIB  -> 초기화
────────────────────────────────────────────────────
*/

// =========================================================
// [상수]
#define NUM_SERVOS 6

#define TYPE_SMALL_NORMAL    1
#define TYPE_MEDIUM_NORMAL   2
#define TYPE_BIG_NORMAL      3
#define TYPE_SMALL_ABNORMAL  4
#define TYPE_MEDIUM_ABNORMAL 5
#define TYPE_BIG_ABNORMAL    6

// =========================================================
// [초기 홈 각도]
float calibrationAngles[6] = {120, 85, 30, 0, 70, 130};

// =========================================================
// [자동 시퀀스 경로]
float customPathSmall[5][6] = {
  {120,100,60,0,70,20},
  {120,80,60,0,70,20},
  {5,80,65,0,70,20},
  {5,100,65,0,70,20},
  {5,100,65,0,70,140}
};

float customPathMedium[5][6] = {
  {120,100,60,0,70,20},
  {120,80,60,0,70,20},
  {50,80,65,0,70,20},
  {50,100,100,0,70,20},
  {50,110,75,0,70,140}
};

float customPathBig[5][6] = {
  {120,100,60,0,70,20},
  {120,80,60,0,70,20},
  {80,80,65,0,70,20},
  {80,100,85,0,70,20},
  {80,120,85,0,70,140}
};

float customPathAbnormal[5][6] = {
  {120,100,60,0,70,20},
  {120,80,60,0,70,20},
  {120,80,95,0,70,20},
  {120,110,95,0,70,20},
  {120,110,95,0,70,140}
};

float (*activePath)[6] = customPathSmall;

// =========================================================
// [하드웨어]
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
SoftwareSerial Bluetooth(3, 4); // RX, TX

int channels[NUM_SERVOS]  = {0,1,2,3,4,5};
int servoType[NUM_SERVOS] = {1,1,1,0,0,2};

// =========================================================
// [제어 변수]
float currentAngle[NUM_SERVOS];
float startAngle[NUM_SERVOS];
float targetAngle[NUM_SERVOS];

unsigned long moveStartTime[NUM_SERVOS];
unsigned long moveDuration[NUM_SERVOS];
bool isMoving[NUM_SERVOS];

int speedFactor = 15;

bool isSequenceRunning = false;
int sequenceStep = 0;
unsigned long stepTimer = 0;
const int stepPause = 800;

// =========================================================
// [서보 제어 함수]
int angleToPulse(int angle, int type) {
  switch (type) {
    case 0: return map(angle, 0, 180, 150, 550);
    case 1: return map(angle, 0, 180, 150, 650);
    case 2: return map(angle, 0, 180, 160, 540);
    default: return 0;
  }
}

void setTarget(int id, float angle) {
  startAngle[id] = currentAngle[id];
  targetAngle[id] = angle;
  moveStartTime[id] = millis();
  float dist = abs(targetAngle[id] - startAngle[id]);
  moveDuration[id] = max(300, (int)(dist * speedFactor));
  isMoving[id] = true;
}

bool isAllStopped() {
  for (int i = 0; i < NUM_SERVOS; i++)
    if (isMoving[i]) return false;
  return true;
}

void moveToHome() {
  for (int i = 0; i < NUM_SERVOS; i++)
    setTarget(i, calibrationAngles[i]);
}

void emergencyStop() {
  isSequenceRunning = false;
  for (int i = 0; i < NUM_SERVOS; i++) {
    isMoving[i] = false;
    targetAngle[i] = currentAngle[i];
  }
  Serial.println("STOPPED");
}

void updateServosSCurve() {
  unsigned long now = millis();

  for (int i = 0; i < NUM_SERVOS; i++) {
    if (!isMoving[i]) continue;

    float t = (now - moveStartTime[i]) / (float)moveDuration[i];
    if (t >= 1.0) {
      t = 1.0;
      isMoving[i] = false;
    }

    float ease = t * t * (3 - 2 * t);
    currentAngle[i] =
      startAngle[i] + (targetAngle[i] - startAngle[i]) * ease;

    pwm.setPWM(channels[i], 0,
      angleToPulse((int)currentAngle[i], servoType[i]));
  }
}

void selectPathByType(int type) {
  switch (type) {
    case TYPE_SMALL_NORMAL:  activePath = customPathSmall; break;
    case TYPE_MEDIUM_NORMAL: activePath = customPathMedium; break;
    case TYPE_BIG_NORMAL:    activePath = customPathBig; break;
    default:                activePath = customPathAbnormal; break;
  }
}

void runAutoSequence() {
  if (!isAllStopped() || millis() - stepTimer < stepPause) return;

  if (sequenceStep < 5) {
    for (int i = 0; i < NUM_SERVOS; i++)
      setTarget(i, activePath[sequenceStep][i]);
    sequenceStep++;
  } else {
    moveToHome();
    isSequenceRunning = false;
    Serial.println("DONE");
  }
  stepTimer = millis();
}

// =========================================================
// [명령 처리]
void processCommand(String cmd) {
  cmd.trim();
  Serial.print("RX: ");
  Serial.println(cmd);

  // ===== MIT 앱 수동 서보 제어 =====
  if (cmd.startsWith("s")) {
    int servoId = cmd.charAt(1) - '1';
    if (servoId >= 0 && servoId < NUM_SERVOS) {
      float angle = cmd.substring(2).toFloat();
      angle = constrain(angle, 0, 180);
      setTarget(servoId, angle);
    }
    return;
  }

  if (cmd.startsWith("SORT:")) {
    int type = cmd.substring(5).toInt();
    selectPathByType(type);
    sequenceStep = 0;
    isSequenceRunning = true;
    stepTimer = millis();
  }
  else if (cmd == "STOP") {
    emergencyStop();
  }
  else if (cmd == "START" || cmd == "CALIB") {
    isSequenceRunning = false;
    moveToHome();
  }
}

// =========================================================

void setup() {
  Serial.begin(9600);
  Bluetooth.begin(9600);

  pwm.begin();
  pwm.setPWMFreq(50);

  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = calibrationAngles[i];
    pwm.setPWM(channels[i], 0,
      angleToPulse((int)currentAngle[i], servoType[i]));
  }

  delay(2000);
  Serial.println("READY");
}

void loop() {
  // USB 시리얼
  if (Serial.available()) {
    processCommand(Serial.readStringUntil('\n'));
  }

  // 블루투스 (연속 s 명령 분리 처리)
  if (Bluetooth.available()) {
    String data = Bluetooth.readString();
    int idx = 0;
    while ((idx = data.indexOf('s')) != -1) {
      int next = data.indexOf('s', idx + 1);
      if (next == -1) {
        processCommand(data.substring(idx));
        break;
      } else {
        processCommand(data.substring(idx, next));
        data = data.substring(next);
      }
    }
  }

  updateServosSCurve();

  if (isSequenceRunning) {
    runAutoSequence();
  }
}
