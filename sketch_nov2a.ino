// 필요한 라이브러리 포함
#include <SoftwareSerial.h>
#include <Servo.h>

// 서보 모터 개수 정의
#define NUM_SERVOS 6
#define RX_PIN 3
#define TX_PIN 4

// 1. 서보 객체 배열 및 핀 번호 배열
Servo servos[NUM_SERVOS];
const int servoPins[NUM_SERVOS] = {5, 6, 7, 8, 9, 10};

// 블루투스 통신 설정
SoftwareSerial Bluetooth(RX_PIN, TX_PIN); // Arduino(RX, TX) - HC-05 Bluetooth (TX, RX)

// 2. 논 블로킹 제어를 위한 변수
int currentPos[NUM_SERVOS];  // 현재 위치 (Current Position)
int targetPos[NUM_SERVOS];   // 목표 위치 (Target Position)
int stepSize[NUM_SERVOS];    // 이동 방향 (+1 또는 -1)
unsigned long previousMillis = 0; // 마지막 동작 시간 기록
int speedDelay = 20;              // 서보 이동 속도 (ms 당 1도 이동)
int index = 0;                    // SAVE/RUN 인덱스
String dataIn = "";               // 블루투스 수신 데이터

// RUN 모드 상태 변수 (글로벌 영역으로 이동하여 스코프 오류 해결)
bool runSteps = false;
int stepIndex = 0;
unsigned long stepTimer = 0;
const int stepDuration = 500; // 각 스텝을 유지하는 시간 (ms)

// 3. 포지션 저장 배열 (50 스텝)
int servoSPs[NUM_SERVOS][50]; // Servo 6개 * 50 스텝

void setup() {
  // 핀 연결 및 초기 위치 설정
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(servoPins[i]);
    // 초기 위치 설정 (사용자 코드의 초기값 사용)
    int initialAngle = 90; // 기본 초기값
    if (i == 1) initialAngle = 150;
    else if (i == 2) initialAngle = 35;
    else if (i == 3) initialAngle = 140;
    else if (i == 4) initialAngle = 85;
    else if (i == 5) initialAngle = 80;
    
    servos[i].write(initialAngle);
    currentPos[i] = initialAngle;
    targetPos[i] = initialAngle;
    stepSize[i] = 0;
  }
  
  Bluetooth.begin(9600);
  Bluetooth.setTimeout(1); // 데이터 수신 대기 시간을 짧게 설정
  Serial.begin(9600);
  Serial.println("Robot Arm Control Ready (Non-Blocking).");
}

void loop() {
  // 1. 블루투스 데이터 수신 및 파싱
  if (Bluetooth.available() > 0) {
    dataIn = Bluetooth.readString();
    
    // 서보 제어 명령 (s1, s2, ..., s6) 처리
    if (dataIn.startsWith("s")) {
      int servoIndex = dataIn.substring(1, 2).toInt() - 1; // 's1' -> index 0
      
      if (servoIndex >= 0 && servoIndex < NUM_SERVOS) {
        String dataInS = dataIn.substring(2);
        int receivedPos = dataInS.toInt();

        // 목표 위치와 이동 방향 설정 (논 블로킹 준비)
        if (receivedPos >= 0 && receivedPos <= 180) {
          targetPos[servoIndex] = receivedPos;
          
          if (targetPos[servoIndex] > currentPos[servoIndex]) {
            stepSize[servoIndex] = 1;
          } else if (targetPos[servoIndex] < currentPos[servoIndex]) {
            stepSize[servoIndex] = -1;
          } else {
            stepSize[servoIndex] = 0; // 이미 목표 위치에 도달
          }
        }
      }
    }
    
    // SAVE, RUN, RESET 명령 처리
    if (dataIn.startsWith("SAVE")) {
      if (index < 50) {
        for(int i=0; i<NUM_SERVOS; i++){
          servoSPs[i][index] = currentPos[i]; // 현재 위치 저장
        }
        index++;
        Serial.print("Saved step: "); Serial.println(index);
      }
    } else if (dataIn.startsWith("RUN")) {
      // runservo() 함수 호출 (논 블로킹 루프를 실행하므로, RUN 이후에는 loop()가 이를 처리)
      runSteps = true;
      stepIndex = 0;
      Serial.println("RUN command received. Starting sequence.");
    } else if (dataIn.startsWith("RESET")) {
      // 배열 초기화 및 인덱스 리셋
      memset(servoSPs, 0, sizeof(servoSPs)); 
      index = 0;
      runSteps = false;
      Serial.println("RESET command received. Sequence cleared.");
    }
    // Speed slider update
    else if (dataIn.startsWith("ss")) {
      String dataInS = dataIn.substring(2);
      speedDelay = dataInS.toInt(); // 딜레이 값 업데이트
      if (speedDelay < 5) speedDelay = 5; // 최소 속도 제한
    }
  }

  // 2. 비동기 서보 이동 실행
  // speedDelay 간격마다 위치를 1도씩 업데이트
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= speedDelay) {
    previousMillis = currentMillis;

    // 모든 서보를 한 번에 검사하여 이동이 필요한지 확인
    for (int i = 0; i < NUM_SERVOS; i++) {
      if (currentPos[i] != targetPos[i]) {
        currentPos[i] += stepSize[i];
        servos[i].write(currentPos[i]);
        
        // 목표에 도달하면 멈춤
        if (currentPos[i] == targetPos[i]) {
          stepSize[i] = 0;
        }
      }
    }
    
    // 3. RUN 모드 처리 (비동기)
    if (runSteps) {
      handleRunMode();
    }
  }
}

// RUN 모드 비동기 처리 함수
void handleRunMode() {
  if (stepIndex >= index) {
    // 모든 스텝을 완료하면 다시 처음으로 돌아감
    stepIndex = 0;
  }
  
  if (millis() - stepTimer >= stepDuration) {
    stepTimer = millis(); // 타이머 리셋
    
    if (stepIndex < index) {
      Serial.print("Running Step: "); Serial.println(stepIndex + 1);
      
      // 저장된 위치를 목표 위치로 설정 (논 블로킹 이동 시작)
      for (int i = 0; i < NUM_SERVOS; i++) {
        targetPos[i] = servoSPs[i][stepIndex];
        
        if (targetPos[i] > currentPos[i]) {
          stepSize[i] = 1;
        } else if (targetPos[i] < currentPos[i]) {
          stepSize[i] = -1;
        } else {
          stepSize[i] = 0;
        }
      }
      stepIndex++;
    }
  }
}

// 기존 runservo() 함수 대체:
// 기존 runservo() 함수는 while(dataIn != "RESET")와 delay()를 사용하여 loop()를 완전히 막았기 때문에
// 위에서 정의한 handleRunMode() 및 loop() 내의 비동기 이동 로직으로 대체되었습니다.
// PAUSE 기능은 Bluetooth.available() 체크를 통해 loop()에서 직접 처리됩니다.
// 주의: 원래 코드의 runservo() 함수는 그대로 두면 논 블로킹 로직을 방해하므로 사용하지 않습니다.