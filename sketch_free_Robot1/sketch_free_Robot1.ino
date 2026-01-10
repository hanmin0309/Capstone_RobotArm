#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SoftwareSerial.h>
#include <math.h>

// =========================================================
// ★★★ [사용자 설정 구역] 로봇팔 하드웨어 정보 ★★★
const float L1 = 10.5;  // 어깨 ~ 팔꿈치 길이 (cm)
const float L2 = 9.8;   // 팔꿈치 ~ 손목 길이 (cm)

// 캘리브레이션 각도 {베이스, 어깨, 팔꿈치, 손목상하, 손목회전, 그리퍼}
//float calibrationAngles[6] = {90, 100, 60, 0, 70, 140};
//float 캘리브레이션 25_12_13 120, 80, 30, 0, 70, 140

float calibrationAngles[6] = { 120, 80, 30, 0, 70, 140 };
// 120,100,60,0,70,20
//90, 100, 60, 0, 70, 140 = 초깃값
//0번축 값을내리면 오른쪽 값을 올리면 왼쪽 0~130도
//1번축 값 높이면 아래로 내려옴 130도정도 되야 힘을 쓸수있음 150도를 넘어가면 힘을 못씀 // 90도면 올리고 100도면 지면
//2번축 값을 줄이면 아래로내려감 100도 정도는 되야지 땅바닥에 닿는다
//

// 분류 구역 좌표 {x, y, z}
float ZONE_BIG[3] = { 15.0, 10.0, 5.0 };
float ZONE_MEDIUM[3] = { 15.0, 0.0, 5.0 };
float ZONE_SMALL[3] = { 15.0, -10.0, 5.0 };
float ZONE_BAD[3] = { -10.0, 10.0, 5.0 };

// 안전/보정 값
const float SAFE_Z_LIFT = 12.0;      // 물건 들고 이동할 높이
const float SAFE_Z_APPROACH = 5.0;   // 물건 위 대기 높이
const float GRASP_OFFSET = 0.0;      // 집을 때 Z 보정값
const float ZONE_Z_CLEARANCE = 2.0;  // 분류 구역에 내려놓기 전 높이 보정
// =========================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
SoftwareSerial Bluetooth(3, 4);  // RX, TX

#define NUM_SERVOS 6
int channels[NUM_SERVOS] = { 0, 1, 2, 3, 4, 5 };
int servoType[NUM_SERVOS] = { 1, 1, 1, 0, 0, 2 };  // 0:SG90, 1:MG996R, 2:그리퍼

// S-커브 이동 변수
float currentAngle[NUM_SERVOS];
float startAngle[NUM_SERVOS];
float targetAngle[NUM_SERVOS];
unsigned long moveStartTime[NUM_SERVOS];
unsigned long moveDuration[NUM_SERVOS];
bool isMoving[NUM_SERVOS];

// 설정 변수
int speedFactor = 15;

// 상태 관리 변수
bool isWorking = false;          // 분류 작업 중
bool isSequenceRunning = false;  // START 시퀀스
int workStep = 0;
int sequenceStep = 0;
unsigned long stepTimer = 0;
const int stepPause = 500;

// 작업용 타겟 변수
float targetX, targetY, targetZ;
int targetType;

// =========================================================
// PWM 펄스 변환 함수
int angleToPulse(int angle, int type) {
  switch (type) {
    case 0: return map(angle, 0, 180, 150, 550);  // SG90
    case 1: return map(angle, 0, 180, 150, 650);  // MG996R
    case 2: return map(angle, 0, 180, 160, 540);  // 그리퍼
    default: return 0;
  }
}

// =========================================================
void setup() {
  Serial.begin(9600);
  Bluetooth.begin(9600);
  pwm.begin();
  pwm.setPWMFreq(50);

  // 초기화: 캘리브레이션 각도로 이동
  for (int i = 0; i < NUM_SERVOS; i++) {
    float initPos = calibrationAngles[i];
    currentAngle[i] = initPos;
    targetAngle[i] = initPos;
    isMoving[i] = false;
    pwm.setPWM(channels[i], 0, angleToPulse((int)initPos, servoType[i]));
  }
  Serial.println("Ready: Final Integrated System");
}

// =========================================================
void loop() {
  // 1. 명령어 수신 (USB & Bluetooth)
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    processCommand(cmd);
  }
  if (Bluetooth.available() > 0) {
    String cmd = Bluetooth.readString();
    cmd.trim();
    processCommand(cmd);
  }

  // 2. 모터 이동 실행 (S-커브)
  updateServosSCurve();

  // 3. 자동 분류 로직
  if (isWorking) runSortingLogic();

  // 4. 단순 시퀀스 실행 (START 버튼)
  if (isSequenceRunning) runAutoSequence();
}

// =========================================================
// 명령 처리
void processCommand(String cmd) {
  cmd.toUpperCase();

  // [1] 캘리브레이션
  if (cmd == "CALIB") {
    Serial.println("CMD: Move to Calibration Pose");
    isWorking = false;
    isSequenceRunning = false;
    moveToHome();
  }

  // [2] 자동 분류 (SORT:x,y,z,type)
  else if (cmd.startsWith("SORT:")) {
    if (isWorking) return;

    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    int c3 = cmd.indexOf(',', c2 + 1);

    if (c1 > 0 && c2 > 0 && c3 > 0) {
      targetX = cmd.substring(5, c1).toFloat();
      targetY = cmd.substring(c1 + 1, c2).toFloat();
      targetZ = cmd.substring(c2 + 1, c3).toFloat();
      targetType = cmd.substring(c3 + 1).toInt();

      Serial.print("JOB START: Sort Type ");
      Serial.println(targetType);
      isWorking = true;
      workStep = 1;
      stepTimer = millis();
    }
  }

  // [3] 단순 이동 (MOVE:x,y,z)
  else if (cmd.startsWith("MOVE:")) {
    int c1 = cmd.indexOf(',');
    int c2 = cmd.indexOf(',', c1 + 1);
    if (c1 > 0 && c2 > 0) {
      float x = cmd.substring(5, c1).toFloat();
      float y = cmd.substring(c1 + 1, c2).toFloat();
      float z = cmd.substring(c2 + 1).toFloat();
      moveToCoord(x, y, z);
    }
  }

  // [4] 수동 제어 및 정지
  else if (cmd == "PICK")
    setTarget(5, 140);
  else if (cmd == "PLACE") setTarget(5, 70);
  else if (cmd == "STOP") {
    Serial.println("CMD: EMERGENCY STOP");
    isWorking = false;
    isSequenceRunning = false;
    for (int i = 0; i < NUM_SERVOS; i++) {
      targetAngle[i] = currentAngle[i];
      startAngle[i] = currentAngle[i];
      isMoving[i] = false;
      pwm.setPWM(channels[i], 0, angleToPulse((int)currentAngle[i], servoType[i]));
    }
  }

  // [5] 단순 시퀀스 START
  else if (cmd == "START") {
    isSequenceRunning = true;
    sequenceStep = 0;
    stepTimer = millis();
  }
}

// =========================================================
// 자동 분류 알고리즘
void runSortingLogic() {
  if (!isAllStopped()) {
    stepTimer = millis();
    return;
  }
  if (millis() - stepTimer < stepPause) return;

  float* dest;
  if (targetType == 1) dest = ZONE_BIG;
  else if (targetType == 2) dest = ZONE_MEDIUM;
  else if (targetType == 3) dest = ZONE_SMALL;
  else dest = ZONE_BAD;

  switch (workStep) {
    case 1:
      moveToCoord(targetX, targetY, targetZ + SAFE_Z_APPROACH);
      workStep++;
      break;
    case 2:
      moveToCoord(targetX, targetY, targetZ + GRASP_OFFSET);
      workStep++;
      break;
    case 3:
      setTarget(5, 140);
      workStep++;
      break;
    case 4:
      moveToCoord(targetX, targetY, SAFE_Z_LIFT);
      workStep++;
      break;
    case 5:
      moveToCoord(dest[0], dest[1], SAFE_Z_LIFT);
      workStep++;
      break;
    case 6:
      moveToCoord(dest[0], dest[1], dest[2] + ZONE_Z_CLEARANCE);
      workStep++;
      break;
    case 7:
      setTarget(5, 70);
      workStep++;
      break;
    case 8:
      moveToCoord(dest[0], dest[1], SAFE_Z_LIFT);
      workStep++;
      break;
    case 9:
      moveToHome();
      workStep++;
      break;
    case 10:
      Serial.println("DONE");
      isWorking = false;
      workStep = 0;
      break;
  }
  stepTimer = millis();
}

// =========================================================
// 역기구학
void moveToCoord(float x, float y, float z) {
  float theta0 = atan2(y, x) * 180.0 / PI;
  float r = sqrt(x * x + y * y);
  float h = sqrt(r * r + z * z);

  if (h > (L1 + L2)) {
    Serial.println("Error: Out of Reach");
    return;
  }

  float alpha = acos((L1 * L1 + h * h - L2 * L2) / (2 * L1 * h));
  float beta = atan2(z, r);
  float theta1 = (alpha + beta) * 180.0 / PI;

  float gamma = acos((L1 * L1 + L2 * L2 - h * h) / (2 * L1 * L2));
  float theta2 = (PI - gamma) * 180.0 / PI;

  setTarget(0, constrain((int)theta0, 0, 180));
  setTarget(1, constrain((int)theta1, 0, 180));
  setTarget(2, constrain((int)(180 - theta2), 0, 180));
}

// =========================================================
// 홈(캘리브레이션) 위치로 이동
void moveToHome() {
  for (int i = 0; i < NUM_SERVOS; i++) setTarget(i, calibrationAngles[i]);
}

// =========================================================
// S-커브 업데이트
void updateServosSCurve() {
  unsigned long currentMillis = millis();
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (isMoving[i]) {
      float t = (currentMillis - moveStartTime[i]) / (float)moveDuration[i];
      if (t >= 1.0) {
        t = 1.0;
        isMoving[i] = false;
        currentAngle[i] = targetAngle[i];
      } else {
        float ease = t * t * (3 - 2 * t);
        currentAngle[i] = startAngle[i] + (targetAngle[i] - startAngle[i]) * ease;
      }
      pwm.setPWM(channels[i], 0, angleToPulse((int)currentAngle[i], servoType[i]));
    }
  }
}

// =========================================================
// 목표 설정
void setTarget(int id, float angle) {
  if ((int)angle == (int)targetAngle[id]) return;
  startAngle[id] = currentAngle[id];
  targetAngle[id] = angle;
  moveStartTime[id] = millis();
  float distance = abs(targetAngle[id] - startAngle[id]);
  moveDuration[id] = max(300, (int)(distance * speedFactor));
  isMoving[id] = true;
}

// =========================================================
// 정지 확인
bool isAllStopped() {
  for (int i = 0; i < NUM_SERVOS; i++)
    if (isMoving[i]) return false;
  return true;
}

// =========================================================
// 단순 데모 시퀀스 (START 버튼)
void runAutoSequence() {
  if (isAllStopped() && (millis() - stepTimer >= stepPause)) {
    switch (sequenceStep) {
      case 0:
        setTarget(5, 70);
        sequenceStep++;
        break;
      case 1:
        moveToCoord(15, 0, 10);
        sequenceStep++;
        break;
      case 2:
        setTarget(5, 140);
        sequenceStep++;
        break;
      case 3:
        moveToHome();
        isSequenceRunning = false;
        Serial.println("DONE");
        sequenceStep = 0;
        break;
    }
    stepTimer = millis();
  }
  if (!isAllStopped()) stepTimer = millis();
}

// #include <Wire.h>
// #include <Adafruit_PWMServoDriver.h>
// #include <SoftwareSerial.h>
// #include <math.h>

// // =========================================================
// // ★★★ [사용자 설정 구역] ★★★
// const float L1 = 10.5; 
// const float L2 = 9.8; 

// // 업데이트된 캘리브레이션 각도 (베이스, 어깨, 팔꿈치, 손목상하, 손목회전, 그리퍼)
// float calibrationAngles[6] = { 120, 80, 30, 0, 70, 140 };

// // 요청하신 이동 경로 시퀀스 (6개 축 각도 직접 입력형)
// float customPath[5][6] = {
//   {120, 100, 65, 0, 70, 20},
//   {120, 80, 60, 0, 70, 20},
//   {5, 80, 65, 0, 70, 20},
//   {5, 100, 65, 0, 70, 20},
//   {5, 100, 65, 0, 70, 140}
// };

// // 분류 구역 좌표 및 설정값 (기존 유지)
// float ZONE_BIG[3] = { 15.0, 10.0, 5.0 };
// float ZONE_MEDIUM[3] = { 15.0, 0.0, 5.0 };
// float ZONE_SMALL[3] = { 15.0, -10.0, 5.0 };
// float ZONE_BAD[3] = { -10.0, 10.0, 5.0 };

// const float SAFE_Z_LIFT = 12.0;
// const float SAFE_Z_APPROACH = 5.0;
// const float GRASP_OFFSET = 0.0;
// const float ZONE_Z_CLEARANCE = 2.0;
// // =========================================================

// Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();
// SoftwareSerial Bluetooth(3, 4); 

// #define NUM_SERVOS 6
// int channels[NUM_SERVOS] = { 0, 1, 2, 3, 4, 5 };
// int servoType[NUM_SERVOS] = { 1, 1, 1, 0, 0, 2 }; 

// float currentAngle[NUM_SERVOS];
// float startAngle[NUM_SERVOS];
// float targetAngle[NUM_SERVOS];
// unsigned long moveStartTime[NUM_SERVOS];
// unsigned long moveDuration[NUM_SERVOS];
// bool isMoving[NUM_SERVOS];

// int speedFactor = 15;
// bool isWorking = false; 
// bool isSequenceRunning = false; 
// int workStep = 0;
// int sequenceStep = 0;
// unsigned long stepTimer = 0;
// const int stepPause = 800; // 시퀀스 동작 간 안정성을 위해 약간 늘림

// float targetX, targetY, targetZ;
// int targetType;

// // [함수 정의들 - 기존과 동일]
// int angleToPulse(int angle, int type) {
//   switch (type) {
//     case 0: return map(angle, 0, 180, 150, 550); 
//     case 1: return map(angle, 0, 180, 150, 650); 
//     case 2: return map(angle, 0, 180, 160, 540); 
//     default: return 0;
//   }
// }

// void setup() {
//   Serial.begin(9600);
//   Bluetooth.begin(9600);
//   pwm.begin();
//   pwm.setPWMFreq(50);

//   for (int i = 0; i < NUM_SERVOS; i++) {
//     float initPos = calibrationAngles[i];
//     currentAngle[i] = initPos;
//     targetAngle[i] = initPos;
//     isMoving[i] = false;
//     pwm.setPWM(channels[i], 0, angleToPulse((int)initPos, servoType[i]));
//   }
//   Serial.println("System Ready: Custom Sequence Integrated");
// }

// void loop() {
//   if (Serial.available() > 0) processCommand(Serial.readStringUntil('\n'));
//   if (Bluetooth.available() > 0) processCommand(Bluetooth.readString());

//   updateServosSCurve();
//   if (isWorking) runSortingLogic();
//   if (isSequenceRunning) runAutoSequence();
// }

// void processCommand(String cmd) {
//   cmd.toUpperCase();
//   cmd.trim();

//   if (cmd == "CALIB") { moveToHome(); isWorking = false; isSequenceRunning = false; }
//   else if (cmd.startsWith("SORT:")) { /* 기존 SORT 로직 유지 */ }
//   else if (cmd.startsWith("MOVE:")) { /* 기존 MOVE 로직 유지 */ }
//   else if (cmd == "PICK") setTarget(5, 140);
//   else if (cmd == "PLACE") setTarget(5, 70);
//   else if (cmd == "STOP") { 
//     isWorking = false; isSequenceRunning = false; 
//     for(int i=0; i<6; i++) { targetAngle[i] = currentAngle[i]; isMoving[i] = false; }
//   }
//   else if (cmd == "START") {
//     Serial.println("CMD: START SEQUENCE");
//     isSequenceRunning = true;
//     sequenceStep = 0;
//     stepTimer = millis();
//   }
// }

// // =========================================================
// // ★ 핵심 수정 구역: 5단계 시퀀스 및 재보정 로직 ★
// void runAutoSequence() {
//   if (isAllStopped() && (millis() - stepTimer >= stepPause)) {
//     if (sequenceStep < 5) {
//       // 1~5단계 시퀀스 실행
//       Serial.print("Step "); Serial.println(sequenceStep + 1);
//       for (int i = 0; i < NUM_SERVOS; i++) {
//         setTarget(i, customPath[sequenceStep][i]);
//       }
//       sequenceStep++;
//     } 
//     else if (sequenceStep == 5) {
//       // 모든 단계 완료 후 다시 캘리브레이션 위치로 복귀
//       Serial.println("Sequence Complete. Re-Calibrating...");
//       moveToHome();
//       sequenceStep++;
//     }
//     else {
//       // 종료
//       isSequenceRunning = false;
//       sequenceStep = 0;
//       Serial.println("ALL DONE");
//     }
//     stepTimer = millis();
//   }
//   if (!isAllStopped()) stepTimer = millis();
// }
// // =========================================================

// // [나머지 헬퍼 함수들 - 기존 유지]
// void runSortingLogic() { /* 기존 내용 생략 - 코드에 포함되어 있음 */ }
// void moveToCoord(float x, float y, float z) { /* 기존 내용 생략 */ }
// void moveToHome() { for (int i = 0; i < NUM_SERVOS; i++) setTarget(i, calibrationAngles[i]); }
// void updateServosSCurve() {
//   unsigned long currentMillis = millis();
//   for (int i = 0; i < NUM_SERVOS; i++) {
//     if (isMoving[i]) {
//       float t = (currentMillis - moveStartTime[i]) / (float)moveDuration[i];
//       if (t >= 1.0) { t = 1.0; isMoving[i] = false; currentAngle[i] = targetAngle[i]; }
//       else { float ease = t * t * (3 - 2 * t); currentAngle[i] = startAngle[i] + (targetAngle[i] - startAngle[i]) * ease; }
//       pwm.setPWM(channels[i], 0, angleToPulse((int)currentAngle[i], servoType[i]));
//     }
//   }
// }
// void setTarget(int id, float angle) {
//   if ((int)angle == (int)targetAngle[id]) return;
//   startAngle[id] = currentAngle[id];
//   targetAngle[id] = angle;
//   moveStartTime[id] = millis();
//   float distance = abs(targetAngle[id] - startAngle[id]);
//   moveDuration[id] = max(300, (int)(distance * speedFactor));
//   isMoving[id] = true;
// }
// bool isAllStopped() { for (int i = 0; i < NUM_SERVOS; i++) if (isMoving[i]) return false; return true; }
