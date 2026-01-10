#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SoftwareSerial.h>
#include <math.h>

/*
────────────────────────────────────────────────────
[로봇팔 통합 제어기]
- SORT:x -> 객체 분류 (1~6)
- START  -> 시작/홈 이동
- STOP   -> 비상 정지
- CALIB  -> 초기화 (Calibration)
────────────────────────────────────────────────────
*/

// =========================================================
// [기구학 파라미터 & 상수]
#define NUM_SERVOS 6

// Python에서 넘어오는 분류 코드 정의
#define TYPE_SMALL_NORMAL    1
#define TYPE_MEDIUM_NORMAL   2
#define TYPE_BIG_NORMAL      3
#define TYPE_SMALL_ABNORMAL  4
#define TYPE_MEDIUM_ABNORMAL 5
#define TYPE_BIG_ABNORMAL    6

// =========================================================
// [초기 캘리브레이션 자세 (Home)]
float calibrationAngles[6] = {120, 85, 30, 0, 70, 130};

// =========================================================
// [타입별 자동 시퀀스 경로]

// --- 소형 (TYPE 1) ---
float customPathSmall[5][6] = {
  {120, 100, 60, 0, 70, 20},
  {120, 80,  60, 0, 70, 20},
  {5,   80,  65, 0, 70, 20},
  {5,  100, 65, 0, 70, 20},
  {5,  100, 65, 0, 70, 140}
};

// --- 중형 (TYPE 2) ---
float customPathMedium[5][6] = {
  {120, 100, 60, 0, 70, 20},
  {120, 80,  60, 0, 70, 20},
  {50,  80,  65, 0, 70, 20},
  {50, 100, 100, 0, 70, 20},
  {50, 110, 75, 0, 70, 140}
};

// --- 대형 (TYPE 3) ---
float customPathBig[5][6] = {
  {120, 100, 60, 0, 70, 20},
  {120, 80, 60, 0, 70, 20},
  {80, 80, 65, 0, 70, 20},
  {80, 100, 85, 0, 70, 20},
  {80, 120, 85, 0, 70, 140}
};

// --- 불량품 (TYPE 4, 5, 6) ---
float customPathAbnormal[5][6] = {
  {120, 100, 60, 0, 70, 20},  
  {120, 80,  60, 0, 70, 20},  
  {120, 80,  95, 0, 70, 20},  // 160도로 폐기
  {120, 110, 95, 0, 70, 20},  
  {120, 110, 95, 0, 70, 140}  
};

float (*activePath)[6] = customPathSmall;

// =========================================================
// [하드웨어 설정]
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
SoftwareSerial Bluetooth(3, 4);

int channels[NUM_SERVOS]  = {0, 1, 2, 3, 4, 5};
int servoType[NUM_SERVOS] = {1, 1, 1, 0, 0, 2}; 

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
// [함수 구현]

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

// [비상 정지]
void emergencyStop() {
  isSequenceRunning = false; // 시퀀스 중단
  for (int i = 0; i < NUM_SERVOS; i++) {
    isMoving[i] = false; // 이동 플래그 해제
    targetAngle[i] = currentAngle[i]; // 목표를 현재 위치로 고정 (제자리 멈춤)
    startAngle[i] = currentAngle[i];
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
    currentAngle[i] = startAngle[i] + (targetAngle[i] - startAngle[i]) * ease;

    pwm.setPWM(channels[i], 0, angleToPulse((int)currentAngle[i], servoType[i]));
  }
}

void selectPathByType(int type) {
  switch (type) {
    case TYPE_SMALL_NORMAL:    activePath = customPathSmall; break;
    case TYPE_MEDIUM_NORMAL:   activePath = customPathMedium; break;
    case TYPE_BIG_NORMAL:      activePath = customPathBig; break;
    case TYPE_SMALL_ABNORMAL:  
    case TYPE_MEDIUM_ABNORMAL: 
    case TYPE_BIG_ABNORMAL:    
      activePath = customPathAbnormal; 
      break;
    default: activePath = customPathSmall; break;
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
// [★ 명령어 처리 핵심 함수 수정됨 ★]
void processCommand(String cmd) {
  cmd.trim(); 

  

  // 1. SORT 명령 (기존)
  if (cmd.startsWith("SORT:")) {
    int type = cmd.substring(5).toInt();
    if (type >= 1 && type <= 6) {
      selectPathByType(type);
      sequenceStep = 0;
      isSequenceRunning = true;
      stepTimer = millis();
    }
  }
  // 2. STOP 명령 (버튼 연동)
  else if (cmd == "STOP") {
    emergencyStop(); // 즉시 정지
  }
  // 3. START / CALIB 명령 (버튼 연동)
  else if (cmd == "START" || cmd == "CALIB") {
    // 시퀀스 중단 후 홈 위치로 이동
    isSequenceRunning = false;
    moveToHome();
    Serial.println("HOMING");
  }
}

// =========================================================

void setup() {
  Serial.begin(9600);    
  Bluetooth.begin(9600); 
  
  pwm.begin();
  pwm.setPWMFreq(50);

  // 초기 자세
  for (int i = 0; i < NUM_SERVOS; i++) {
    currentAngle[i] = calibrationAngles[i];
    targetAngle[i] = calibrationAngles[i];
    isMoving[i] = false;
    pwm.setPWM(channels[i], 0, angleToPulse((int)currentAngle[i], servoType[i]));
  }

  delay(2000);
  Serial.println("READY"); 
}

void loop() {
  if (Serial.available()) {
    processCommand(Serial.readStringUntil('\n'));
  }

  if (Bluetooth.available()) {
    processCommand(Bluetooth.readStringUntil('\n'));
  }

  updateServosSCurve();

  if (isSequenceRunning) {
    runAutoSequence();
  }
}