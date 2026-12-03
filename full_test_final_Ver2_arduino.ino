// ==========================================
// 1. 핀 번호 할당 및 변수 선언 (통합 핀맵)
// ==========================================

// 🔹 [X축 운송대] 스텝 모터 및 리밋 센서 (직선 이동)
#define DIR_PIN 2
#define STEP_PIN 3
#define LIMIT_X_LEFT 24  // 세정 스테이션 쪽 리밋
#define LIMIT_X_RIGHT 22 // 적재 스테이션 쪽 리밋

// 🔹 [세정 브러쉬] L298N #1 (채널 A)
#define BRUSH_ENA 10
#define BRUSH_IN1 9
#define BRUSH_IN2 8

// 🔹 [적재함 그리퍼 Z축] L298N #1 (채널 B)
#define GRIPPER_ENB 13
#define GRIPPER_IN3 12
#define GRIPPER_IN4 11

// 🔹 [세정상판 왼쪽 모터] L298N #2 (채널 A)
#define PLATE_L_ENA 5
#define PLATE_L_IN1 6
#define PLATE_L_IN2 7
#define LIMIT_Z_LEFT 26  // 상판 왼쪽 하단 리밋 스위치

// 🔹 [세정상판 오른쪽 모터] L298N #2 (채널 B)
#define PLATE_R_ENB 4
#define PLATE_R_IN3 23
#define PLATE_R_IN4 25
#define LIMIT_Z_RIGHT 52 // 상판 오른쪽 하단 리밋 스위치

// 🚨 비상정지(E-STOP) 감지 핀 (A접점 NO 연결용)
#define ESTOP_PIN 28

// ==========================================================
// ★★★ [하드웨어 튜닝 종합 제어판] 모든 파라미터 제어 구역 ★★★
// ==========================================================

// 💡 [신규] 절대 영점(앱솔루트 호밍) 스마트 복귀 파라미터
#define STEPS_TO_CENTER    3867  // 🌟 세정 스테이션 리밋부터 검사부 중앙(0점)까지의 스텝 수 (단독 코드로 측정 후 입력)

// 🚀 [A] 속도 및 파워 제어
#define STEP_DELAY_GO      1000  
#define STEP_DELAY_RETURN  800  
#define BRUSH_SPEED        230  

#define PLATE_L_UP_SPEED   255
#define PLATE_R_UP_SPEED   255  
#define PLATE_L_DOWN_SPEED 200  
#define PLATE_R_DOWN_SPEED 200  

#define GRIPPER_UP_SPEED   255  
#define GRIPPER_DOWN_SPEED 200  

// ⏱️ [B] 시간 제어 (상/하강 개별 시간 제어)
#define PLATE_L_UP_TIME    3500  
#define PLATE_R_UP_TIME    3500  
#define GRIPPER_DOWN_TIME  6000  
#define GRIPPER_UP_TIME    7000  
#define STABILIZE_DELAY    1000  
#define BRUSH_BUFFER_TIME  500  

// ⏱️ [C] 오염도별 자동 세정 시간 제어 (비전 판독 연동)
#define CLEAN_TIME_LV1     8000  
#define CLEAN_TIME_LV2     9000  
#define CLEAN_TIME_LV3     10000

// 🔄 [D] 방향 제어
#define DIR_TO_CLEAN       LOW   // 좌측(+) 세정 스테이션 방향
#define DIR_TO_UNLOAD      HIGH  // 우측(-) 적재 스테이션 방향

#define PLATE_L_DOWN_IN1   HIGH  
#define PLATE_L_DOWN_IN2   LOW  
#define PLATE_R_DOWN_IN3   LOW  
#define PLATE_R_DOWN_IN4   HIGH  

#define BRUSH_SPIN_IN1     HIGH  
#define BRUSH_SPIN_IN2     LOW  
#define GRIPPER_UP_IN3     LOW  
#define GRIPPER_UP_IN4     HIGH  

// 💡 [E] 스마트 복귀 중력 보정 계수 파라미터
#define GRAVITY_DOWN_MULT  0.8   // 하강(중력 순행): 70% 시간 부여 (부드러운 디폴트 복귀)

// ==========================================================

long current_X_steps = 0;      
unsigned long gripper_pos_ms = 0; // 💡 그리퍼 상승 누적 시간 기록용

int jog_X_dir = 0;

enum SystemState { IDLE, RUNNING, PAUSED, ABORTED, MANUAL_MODE, E_STOP };
SystemState sysState = IDLE;
bool softwareEStop = false;

int savedMotorStates[8];
unsigned int stepPollCounter = 0;

void resetTrackingData() {
    current_X_steps = 0;
    gripper_pos_ms = 0;
}

void printMainMenu() {
  Serial.println("\n┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓");
  Serial.println("┃ 🌟 [메인 대기 모드] 시스템 명령 대기 중...    ┃");
  Serial.println("┣━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┫");
  Serial.println("┃ ▶ [자동 공정 실행]                           ┃");
  Serial.println("┃  'F' : 1단계 세정 (6초)                       ┃");
  Serial.println("┃  'G' : 2단계 세정 (8초)                       ┃");
  Serial.println("┃  'H' : 3단계 심층 세정 (10초)                 ┃");
  Serial.println("┃  'E' : 불량 배출 (적재함으로 이동)            ┃");
  Serial.println("┃                                               ┃");
  Serial.println("┃ ⚙️ [시스템 제어]                              ┃");
  Serial.println("┃  'M' : 🛠️ 수동 제어(Jog) 모드 진입            ┃");
  Serial.println("┃  'S' : ⏸️ 일시 정지 (PAUSE)                   ┃");
  Serial.println("┃  'C' : ▶️ 작업 재개 (RESUME)                  ┃");
  Serial.println("┃  'X' : 🚨 공정 강제 파기 (스마트 복귀 실행)   ┃");
  Serial.println("┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛\n");
}

void printManualMenu() {
  Serial.println("\n┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓");
  Serial.println("┃ 🛠️ [수동 제어(Jog) 모드] 통제권 획득!         ┃");
  Serial.println("┣━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┫");
  Serial.println("┃ 🔹 [운송대 X축]   'L' : 좌측  | 'R' : 우측    ┃");
  Serial.println("┃ 🔹 [세정상판 Z축] 'U' : 상승  | 'D' : 하강    ┃");
  Serial.println("┃ 🔹 [그리퍼 Z축]   'I' : 상승  | 'K' : 하강    ┃");
  Serial.println("┃ ⚙️ [상판 좌우 독립] 1,2(좌측) | 3,4(우측)     ┃");
  Serial.println("┃ 🛑 [명령 취소] 'P' : 구동 중인 모터 즉시 정지 ┃");
  Serial.println("┃ 💡 [안전 탈출] 'Q' : 현재 위치를 0점으로 저장 ┃");
  Serial.println("┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛\n");
}

void setup() {
  Serial.begin(9600);
  pinMode(DIR_PIN, OUTPUT); pinMode(STEP_PIN, OUTPUT);
  digitalWrite(DIR_PIN, LOW); digitalWrite(STEP_PIN, LOW);

  pinMode(LIMIT_X_LEFT, INPUT_PULLUP); pinMode(LIMIT_X_RIGHT, INPUT_PULLUP);
  pinMode(LIMIT_Z_LEFT, INPUT_PULLUP); pinMode(LIMIT_Z_RIGHT, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT_PULLUP);

  pinMode(BRUSH_ENA, OUTPUT); pinMode(BRUSH_IN1, OUTPUT); pinMode(BRUSH_IN2, OUTPUT);
  pinMode(GRIPPER_ENB, OUTPUT); pinMode(GRIPPER_IN3, OUTPUT); pinMode(GRIPPER_IN4, OUTPUT);
  pinMode(PLATE_L_ENA, OUTPUT); pinMode(PLATE_L_IN1, OUTPUT); pinMode(PLATE_L_IN2, OUTPUT);
  pinMode(PLATE_R_ENB, OUTPUT); pinMode(PLATE_R_IN3, OUTPUT); pinMode(PLATE_R_IN4, OUTPUT);

  stopAllMotors();
  delay(500);
  printMainMenu();
}

void pauseAllMotors() {
  savedMotorStates[0] = digitalRead(BRUSH_IN1); savedMotorStates[1] = digitalRead(BRUSH_IN2);
  savedMotorStates[2] = digitalRead(GRIPPER_IN3); savedMotorStates[3] = digitalRead(GRIPPER_IN4);
  savedMotorStates[4] = digitalRead(PLATE_L_IN1); savedMotorStates[5] = digitalRead(PLATE_L_IN2);
  savedMotorStates[6] = digitalRead(PLATE_R_IN3); savedMotorStates[7] = digitalRead(PLATE_R_IN4);
 
  digitalWrite(BRUSH_IN1, LOW); digitalWrite(BRUSH_IN2, LOW); analogWrite(BRUSH_ENA, 0);
  digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW); analogWrite(GRIPPER_ENB, 0);
  digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW); analogWrite(PLATE_L_ENA, 0);
  digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW); analogWrite(PLATE_R_ENB, 0);
}

void resumeAllMotors() {
  digitalWrite(BRUSH_IN1, savedMotorStates[0]); digitalWrite(BRUSH_IN2, savedMotorStates[1]);
  if(savedMotorStates[0] || savedMotorStates[1]) analogWrite(BRUSH_ENA, BRUSH_SPEED);

  digitalWrite(GRIPPER_IN3, savedMotorStates[2]); digitalWrite(GRIPPER_IN4, savedMotorStates[3]);
  if(savedMotorStates[2] == GRIPPER_UP_IN3 && savedMotorStates[3] == GRIPPER_UP_IN4) analogWrite(GRIPPER_ENB, GRIPPER_UP_SPEED);
  else if(savedMotorStates[2] != LOW || savedMotorStates[3] != LOW) analogWrite(GRIPPER_ENB, GRIPPER_DOWN_SPEED);

  digitalWrite(PLATE_L_IN1, savedMotorStates[4]); digitalWrite(PLATE_L_IN2, savedMotorStates[5]);
  if(savedMotorStates[4] == PLATE_L_DOWN_IN1 && savedMotorStates[5] == PLATE_L_DOWN_IN2) analogWrite(PLATE_L_ENA, PLATE_L_DOWN_SPEED);
  else if(savedMotorStates[4] != LOW || savedMotorStates[5] != LOW) analogWrite(PLATE_L_ENA, PLATE_L_UP_SPEED);

  digitalWrite(PLATE_R_IN3, savedMotorStates[6]); digitalWrite(PLATE_R_IN4, savedMotorStates[7]);
  if(savedMotorStates[6] == PLATE_R_DOWN_IN3 && savedMotorStates[7] == PLATE_R_DOWN_IN4) analogWrite(PLATE_R_ENB, PLATE_R_DOWN_SPEED);
  else if(savedMotorStates[6] != LOW || savedMotorStates[7] != LOW) analogWrite(PLATE_R_ENB, PLATE_R_UP_SPEED);
}

void stopAllMotors() {
  jog_X_dir = 0;
  digitalWrite(BRUSH_IN1, LOW); digitalWrite(BRUSH_IN2, LOW); analogWrite(BRUSH_ENA, 0);
  digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW); analogWrite(GRIPPER_ENB, 0);
  digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW); analogWrite(PLATE_L_ENA, 0);
  digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW); analogWrite(PLATE_R_ENB, 0);
}

void interceptEStop() {
  if (Serial.available() > 0) {
     char c = toupper(Serial.peek());
     if (c == 'Z') { softwareEStop = true; Serial.read(); }
     else if (c == 'W') {
        if (digitalRead(ESTOP_PIN) == LOW) {
            Serial.read();
            Serial.println("\n[HW_ESTOP_ACTIVE]");
        } else {
            softwareEStop = false;
            Serial.read();
        }
     }
  }
}

// 💡 [그리퍼 연동] 앱솔루트 호밍 스마트 복귀 로직
void smartRecovery() {
    Serial.println("\n[RECOVERY_STARTED] 절대 영점 스마트 초기화 시퀀스 시작...");

    bool at_unload = (digitalRead(LIMIT_X_RIGHT) == LOW);

    // 💡 [시나리오 1] 운송대가 적재함 도착 상태에서 그리퍼가 올라가 있다면? (먼저 하강)
    if (at_unload && gripper_pos_ms > 0) {
        Serial.println(" >> [특수 0단계] 적재함 도착 상태: 그리퍼 선행 하강 복구");
        unsigned long req_G = gripper_pos_ms * GRAVITY_DOWN_MULT;
        unsigned long last_time = millis();
        digitalWrite(GRIPPER_IN3, !GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, !GRIPPER_UP_IN4);
        analogWrite(GRIPPER_ENB, GRIPPER_DOWN_SPEED);

        while(req_G > 0) {
            checkEStop();
            if (sysState == E_STOP || sysState == ABORTED) {
                gripper_pos_ms = req_G / GRAVITY_DOWN_MULT; // 멈추면 남은 시간 다시 저장
                stopAllMotors(); return;
            }
            unsigned long now = millis(); unsigned long dt = now - last_time; last_time = now;
            if (req_G > dt) req_G -= dt; else req_G = 0;
        }
        analogWrite(GRIPPER_ENB, 0);
        digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW);
        gripper_pos_ms = 0; // 디폴트 상태(바닥) 완료
        delay(500);
    }

    Serial.println(" >> 1단계: 세정 상판 하강 (0점 정렬)");
    digitalWrite(PLATE_L_IN1, PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, PLATE_L_DOWN_IN2);
    digitalWrite(PLATE_R_IN3, PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, PLATE_R_DOWN_IN4);
    analogWrite(PLATE_L_ENA, PLATE_L_DOWN_SPEED);
    analogWrite(PLATE_R_ENB, PLATE_R_DOWN_SPEED);

    bool l_downDone = false; bool r_downDone = false;
    while (!l_downDone || !r_downDone) {
        checkEStop(); if (sysState == E_STOP || sysState == ABORTED) { stopAllMotors(); return; }
       
        if (!l_downDone && digitalRead(LIMIT_Z_LEFT) == LOW) {
            delay(15);
            if(digitalRead(LIMIT_Z_LEFT) == LOW) {
                analogWrite(PLATE_L_ENA, 0);
                digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW);
                l_downDone = true;
            }
        }
        if (!r_downDone && digitalRead(LIMIT_Z_RIGHT) == LOW) {
            delay(15);
            if(digitalRead(LIMIT_Z_RIGHT) == LOW) {
                analogWrite(PLATE_R_ENB, 0);
                digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW);
                r_downDone = true;
            }
        }
    }
    delay(500);

    Serial.println(" >> 2단계: 세정 상판 상승 (간섭 회피)");
    digitalWrite(PLATE_L_IN1, !PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, !PLATE_L_DOWN_IN2);
    digitalWrite(PLATE_R_IN3, !PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, !PLATE_R_DOWN_IN4);
    analogWrite(PLATE_L_ENA, PLATE_L_UP_SPEED);
    analogWrite(PLATE_R_ENB, PLATE_R_UP_SPEED);

    unsigned long upStart = millis();
    bool l_upDone = false; bool r_upDone = false;
    while (!l_upDone || !r_upDone) {
        checkEStop(); if (sysState == E_STOP || sysState == ABORTED) { stopAllMotors(); return; }
        unsigned long elapsed = millis() - upStart;
        if (!l_upDone && elapsed >= PLATE_L_UP_TIME) {
            analogWrite(PLATE_L_ENA, 0);
            digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW);
            l_upDone = true;
        }
        if (!r_upDone && elapsed >= PLATE_R_UP_TIME) {
            analogWrite(PLATE_R_ENB, 0);
            digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW);
            r_upDone = true;
        }
    }
    delay(500);

    Serial.println(" >> 3단계: X축 좌측 한계점(리밋) 탐색");
    digitalWrite(DIR_PIN, DIR_TO_CLEAN);
    while (digitalRead(LIMIT_X_LEFT) == HIGH) {
        checkEStop(); if (sysState == E_STOP || sysState == ABORTED) { stopAllMotors(); return; }
        digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_DELAY_RETURN);
        digitalWrite(STEP_PIN, LOW); delayMicroseconds(STEP_DELAY_RETURN);
    }
    delay(500);

    Serial.println(" >> 4단계: X축 지정된 스텝(STEPS_TO_CENTER)만큼 0점 복귀");
    digitalWrite(DIR_PIN, DIR_TO_UNLOAD);
    for (long i = 0; i < STEPS_TO_CENTER; i++) {
        checkEStop(); if (sysState == E_STOP || sysState == ABORTED) { stopAllMotors(); return; }
       
        if (digitalRead(LIMIT_X_RIGHT) == LOW) {
            stopAllMotors(); sysState = MANUAL_MODE;
            Serial.println("\n[LIMIT_HIT_DURING_RECOVERY]");
            return;
        }
        digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_DELAY_RETURN);
        digitalWrite(STEP_PIN, LOW); delayMicroseconds(STEP_DELAY_RETURN);
    }
    delay(500);

    // 💡 [시나리오 2] 배출 완료 후 복귀 중(적재함 아님) 그리퍼가 허공에 떠 있다면?
    if (!at_unload && gripper_pos_ms > 0) {
        Serial.println(" >> [특수 5단계] 운송대 0점 복귀 완료 후, 허공의 그리퍼 하강 원상복구");
        unsigned long req_G = GRIPPER_DOWN_TIME; // 완벽한 바닥 터치를 위해 기본 하강시간 부여
        unsigned long last_time = millis();
        digitalWrite(GRIPPER_IN3, !GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, !GRIPPER_UP_IN4);
        analogWrite(GRIPPER_ENB, GRIPPER_DOWN_SPEED);

        while(req_G > 0) {
            checkEStop();
            if (sysState == E_STOP || sysState == ABORTED) {
                gripper_pos_ms = GRIPPER_UP_TIME; // 도중에 멈추면 다시 올랐다고 가정하고 나중에 또 내리도록 방어
                stopAllMotors(); return;
            }
            unsigned long now = millis(); unsigned long dt = now - last_time; last_time = now;
            if (req_G > dt) req_G -= dt; else req_G = 0;
        }
        analogWrite(GRIPPER_ENB, 0);
        digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW);
        gripper_pos_ms = 0; // 디폴트 상태(바닥) 완료
    }
   
    resetTrackingData();
    sysState = IDLE;
    Serial.println("\n[RECOVERY_DONE]");
    printMainMenu();
}

void checkEStop() {
  interceptEStop();
 
  static bool lastRawReading = false;
  static unsigned long lastDebounceTime = 0;
  static bool validatedHwPressed = false;
  unsigned long debounceDelay = 50;

  bool currentRawReading = (digitalRead(ESTOP_PIN) == LOW);

  if (currentRawReading != lastRawReading) {
      lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > debounceDelay) {
      if (currentRawReading != validatedHwPressed) {
          validatedHwPressed = currentRawReading;
      }
  }
  lastRawReading = currentRawReading;

  static bool lastEStopState = false;
  static bool lastHwPressed = false;

  bool hwPressed = validatedHwPressed;
  bool currentEStopState = hwPressed || softwareEStop;

  if (currentEStopState && !lastEStopState) {
    stopAllMotors();
    sysState = E_STOP;
    softwareEStop = true;
    if (hwPressed) Serial.println("\n[HW_ESTOP]");
    else Serial.println("\n[SW_ESTOP]");
  }
  else if (currentEStopState && lastEStopState) {
      if (hwPressed && !lastHwPressed) {
          Serial.println("\n[HW_ESTOP]");
      }
      else if (!hwPressed && lastHwPressed) {
          Serial.println("\n[HW_ESTOP_RELEASED]");
      }
  }
  else if (!currentEStopState && lastEStopState) {
    lastEStopState = currentEStopState;
    lastHwPressed = hwPressed;
   
    sysState = RUNNING;
    smartRecovery();    
    return;
  }
 
  if (currentEStopState) {
    while(Serial.available() > 0) {
      char c = toupper(Serial.peek());
      if (c != 'W' && c != 'Z') { Serial.read(); }
      else { break; }
    }
    sysState = E_STOP;
  }
  lastEStopState = currentEStopState;
  lastHwPressed = hwPressed;
}

void checkCommand() {
  checkEStop();
  if (sysState == E_STOP || sysState == MANUAL_MODE || sysState == ABORTED) return;

  while (Serial.available() > 0) {
    char cmd = toupper(Serial.peek());
    if (cmd == '\n' || cmd == '\r' || cmd == ' ') { Serial.read(); continue; }

    if (cmd == 'M' || cmd == 'S' || cmd == 'C' || cmd == 'X') {
      Serial.read();
      if (cmd == 'M') {
        sysState = MANUAL_MODE; stopAllMotors(); printManualMenu();
      }
      else if (cmd == 'S' && sysState == RUNNING) {
        sysState = PAUSED; pauseAllMotors(); Serial.println("\n🚨 [PAUSED] 시스템 일시 정지");
      }
      else if (cmd == 'C' && sysState == PAUSED) {
        Serial.println("\n▶ [RESUMED] 작업 재개..."); resumeAllMotors(); sysState = RUNNING;
      }
      else if (cmd == 'X' && sysState != IDLE) {
        stopAllMotors();
        sysState = ABORTED;
        Serial.println("\n🚨 [강제 파기] 진행 중인 시퀀스를 즉시 파기하고 0점으로 스마트 복귀합니다.");
      }
    } else {
      if (sysState == IDLE) break;
      else Serial.read();
    }
  }
}

void pausableDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    checkCommand();
    if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
    if (sysState == PAUSED) {
      unsigned long pauseStart = millis();
      while (sysState == PAUSED) checkCommand();
      if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
      start += (millis() - pauseStart);
    }
  }
}

bool doStepTracked(int currentStepDelay, int dir) {
  if (stepPollCounter++ % 15 == 0) {
    checkCommand();
    if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return false;
    while (sysState == PAUSED) {
      checkCommand();
      if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return false;
    }
  }
  digitalWrite(STEP_PIN, HIGH); delayMicroseconds(currentStepDelay);
  digitalWrite(STEP_PIN, LOW); delayMicroseconds(currentStepDelay);
  current_X_steps += dir;
  return true;
}

void autoLevelingDownTracked() {
  bool leftDone = false; bool rightDone = false;
  digitalWrite(PLATE_L_IN1, PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, PLATE_L_DOWN_IN2);
  digitalWrite(PLATE_R_IN3, PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, PLATE_R_DOWN_IN4);
  analogWrite(PLATE_L_ENA, PLATE_L_DOWN_SPEED); analogWrite(PLATE_R_ENB, PLATE_R_DOWN_SPEED);

  while (!leftDone || !rightDone) {
    checkCommand();
    if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
    while (sysState == PAUSED) {
        checkCommand();
        if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
    }

    if (!leftDone && digitalRead(LIMIT_Z_LEFT) == LOW) {
      delay(15);
      if (digitalRead(LIMIT_Z_LEFT) == LOW) {
          analogWrite(PLATE_L_ENA, 0);
          digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW);
          leftDone = true;
      }
    }
    if (!rightDone && digitalRead(LIMIT_Z_RIGHT) == LOW) {
      delay(15);
      if (digitalRead(LIMIT_Z_RIGHT) == LOW) {
          analogWrite(PLATE_R_ENB, 0);
          digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW);
          rightDone = true;
      }
    }
  }
}

void handleManualMode() {
  if (Serial.available() > 0) {
    char mCmd = toupper(Serial.read());
    if (mCmd == '\n' || mCmd == '\r' || mCmd == ' ') return;

    if (mCmd == 'P') { stopAllMotors(); }
    else if (mCmd == 'L') { jog_X_dir = 1; digitalWrite(DIR_PIN, DIR_TO_CLEAN); }
    else if (mCmd == 'R') { jog_X_dir = -1; digitalWrite(DIR_PIN, DIR_TO_UNLOAD); }
    else if (mCmd == 'U') { digitalWrite(PLATE_L_IN1, !PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, !PLATE_L_DOWN_IN2); analogWrite(PLATE_L_ENA, PLATE_L_UP_SPEED); digitalWrite(PLATE_R_IN3, !PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, !PLATE_R_DOWN_IN4); analogWrite(PLATE_R_ENB, PLATE_R_UP_SPEED); }
    else if (mCmd == 'D') { if (digitalRead(LIMIT_Z_LEFT) == HIGH) { digitalWrite(PLATE_L_IN1, PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, PLATE_L_DOWN_IN2); analogWrite(PLATE_L_ENA, PLATE_L_DOWN_SPEED); } if (digitalRead(LIMIT_Z_RIGHT) == HIGH) { digitalWrite(PLATE_R_IN3, PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, PLATE_R_DOWN_IN4); analogWrite(PLATE_R_ENB, PLATE_R_DOWN_SPEED); } }
    else if (mCmd == '1') { digitalWrite(PLATE_L_IN1, !PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, !PLATE_L_DOWN_IN2); analogWrite(PLATE_L_ENA, PLATE_L_UP_SPEED); }
    else if (mCmd == '2') { if (digitalRead(LIMIT_Z_LEFT) == HIGH) { digitalWrite(PLATE_L_IN1, PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, PLATE_L_DOWN_IN2); analogWrite(PLATE_L_ENA, PLATE_L_DOWN_SPEED); } }
    else if (mCmd == '3') { digitalWrite(PLATE_R_IN3, !PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, !PLATE_R_DOWN_IN4); analogWrite(PLATE_R_ENB, PLATE_R_UP_SPEED); }
    else if (mCmd == '4') { if (digitalRead(LIMIT_Z_RIGHT) == HIGH) { digitalWrite(PLATE_R_IN3, PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, PLATE_R_DOWN_IN4); analogWrite(PLATE_R_ENB, PLATE_R_DOWN_SPEED); } }
    else if (mCmd == 'I') { digitalWrite(GRIPPER_IN3, GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, GRIPPER_UP_IN4); analogWrite(GRIPPER_ENB, GRIPPER_UP_SPEED); }
    else if (mCmd == 'K') { digitalWrite(GRIPPER_IN3, !GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, !GRIPPER_UP_IN4); analogWrite(GRIPPER_ENB, GRIPPER_DOWN_SPEED); }
    else if (mCmd == 'Q') {
      stopAllMotors();
      resetTrackingData();
      sysState = IDLE;
      Serial.println("\n✅ 안전 탈출 : 수동 모드 종료 및 0점 강제 갱신 완료.");
      printMainMenu();
    }
  }

  if (jog_X_dir == 1) {
    if (digitalRead(LIMIT_X_LEFT) == HIGH) {
      digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_DELAY_GO);
      digitalWrite(STEP_PIN, LOW); delayMicroseconds(STEP_DELAY_GO);
    } else { jog_X_dir = 0; }
  }
  else if (jog_X_dir == -1) {
    if (digitalRead(LIMIT_X_RIGHT) == HIGH) {
      digitalWrite(STEP_PIN, HIGH); delayMicroseconds(STEP_DELAY_GO);
      digitalWrite(STEP_PIN, LOW); delayMicroseconds(STEP_DELAY_GO);
    } else { jog_X_dir = 0; }
  }
}

void checkSafetyLimits() {
  if (digitalRead(LIMIT_Z_LEFT) == LOW && digitalRead(PLATE_L_IN1) == PLATE_L_DOWN_IN1) {
    delay(5); if (digitalRead(LIMIT_Z_LEFT) == LOW) { analogWrite(PLATE_L_ENA, 0); }
  }
  if (digitalRead(LIMIT_Z_RIGHT) == LOW && digitalRead(PLATE_R_IN3) == PLATE_R_DOWN_IN3) {
    delay(5); if (digitalRead(LIMIT_Z_RIGHT) == LOW) { analogWrite(PLATE_R_ENB, 0); }
  }
}

void loop() {
  checkCommand();
  if (sysState == E_STOP) return;
  if (sysState == MANUAL_MODE) { handleManualMode(); checkSafetyLimits(); return; }
 
  if (sysState == ABORTED) {
      sysState = RUNNING;
      smartRecovery();
      return;
  }

  if (sysState == IDLE && Serial.available() > 0) {
    char command = toupper(Serial.read());
    if (command == '\r' || command == '\n' || command == ' ') return;

    if (command == 'F' || command == 'G' || command == 'H') {
      sysState = RUNNING;
      int cleanDelay = (command == 'F') ? CLEAN_TIME_LV1 : (command == 'G') ? CLEAN_TIME_LV2 : CLEAN_TIME_LV3;

      digitalWrite(DIR_PIN, DIR_TO_CLEAN);
      while (digitalRead(LIMIT_X_LEFT) == HIGH) { if(!doStepTracked(STEP_DELAY_GO, 1)) return; }

      autoLevelingDownTracked();
      if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
      pausableDelay(STABILIZE_DELAY);

      digitalWrite(BRUSH_IN1, BRUSH_SPIN_IN1); digitalWrite(BRUSH_IN2, BRUSH_SPIN_IN2); analogWrite(BRUSH_ENA, BRUSH_SPEED);
      pausableDelay(cleanDelay/2); if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
      digitalWrite(BRUSH_IN1, LOW); digitalWrite(BRUSH_IN2, LOW); analogWrite(BRUSH_ENA, 0);
      pausableDelay(BRUSH_BUFFER_TIME); if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;
      digitalWrite(BRUSH_IN1, !BRUSH_SPIN_IN1); digitalWrite(BRUSH_IN2, !BRUSH_SPIN_IN2); analogWrite(BRUSH_ENA, BRUSH_SPEED);
      pausableDelay(cleanDelay/2); if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) return;

      digitalWrite(DIR_PIN, !DIR_TO_CLEAN);
      while(current_X_steps > 0) { if(!doStepTracked(STEP_DELAY_RETURN, -1)) return; }

      digitalWrite(BRUSH_IN1, LOW); digitalWrite(BRUSH_IN2, LOW); analogWrite(BRUSH_ENA, 0);
      digitalWrite(PLATE_L_IN1, !PLATE_L_DOWN_IN1); digitalWrite(PLATE_L_IN2, !PLATE_L_DOWN_IN2); analogWrite(PLATE_L_ENA, PLATE_L_UP_SPEED);
      digitalWrite(PLATE_R_IN3, !PLATE_R_DOWN_IN3); digitalWrite(PLATE_R_IN4, !PLATE_R_DOWN_IN4); analogWrite(PLATE_R_ENB, PLATE_R_UP_SPEED);
     
      unsigned long upStart = millis();
      bool l_upDone = false; bool r_upDone = false;
      while (!l_upDone || !r_upDone) {
        checkCommand();  
        if (sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) { stopAllMotors(); return; }
        unsigned long elapsed = millis() - upStart;
       
        if (!l_upDone && elapsed >= PLATE_L_UP_TIME) {
            analogWrite(PLATE_L_ENA, 0);
            digitalWrite(PLATE_L_IN1, LOW); digitalWrite(PLATE_L_IN2, LOW);
            l_upDone = true;
        }
        if (!r_upDone && elapsed >= PLATE_R_UP_TIME) {
            analogWrite(PLATE_R_ENB, 0);
            digitalWrite(PLATE_R_IN3, LOW); digitalWrite(PLATE_R_IN4, LOW);
            r_upDone = true;
        }
      }
     
      resetTrackingData();
      sysState = IDLE;
      Serial.println("\n✅ CLEAN_DONE : 세정 공정 완료");
      printMainMenu();
    }
    else if (command == 'E') {
      sysState = RUNNING;
     
      digitalWrite(DIR_PIN, DIR_TO_UNLOAD);
      while (digitalRead(LIMIT_X_RIGHT) == HIGH) { if(!doStepTracked(STEP_DELAY_GO, -1)) return; }

      // 💡 [핵심 연동] 그리퍼 상승 시 시간 정밀 누적 (E-STOP 대비)
      digitalWrite(GRIPPER_IN3, GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, GRIPPER_UP_IN4); analogWrite(GRIPPER_ENB, GRIPPER_UP_SPEED);
      unsigned long g_start = millis(); unsigned long g_last = g_start;
      while(millis() - g_start < GRIPPER_UP_TIME) {
          checkCommand();
          if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) {
              gripper_pos_ms += (millis() - g_last);
              stopAllMotors(); return;
          }
          while(sysState == PAUSED) {
              unsigned long p=millis(); while(sysState==PAUSED) checkCommand();
              unsigned long d = millis()-p; g_start += d; g_last += d;
          }
          unsigned long now = millis(); gripper_pos_ms += (now - g_last); g_last = now;
      }
      digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW); analogWrite(GRIPPER_ENB, 0);
      pausableDelay(STABILIZE_DELAY);

      digitalWrite(DIR_PIN, !DIR_TO_UNLOAD);
      while(current_X_steps < 0) { if(!doStepTracked(STEP_DELAY_GO, 1)) return; }

      // 💡 [핵심 연동] 그리퍼 하강 시 누적 시간 정밀 차감 (E-STOP 대비)
      digitalWrite(GRIPPER_IN3, !GRIPPER_UP_IN3); digitalWrite(GRIPPER_IN4, !GRIPPER_UP_IN4); analogWrite(GRIPPER_ENB, GRIPPER_DOWN_SPEED);
      g_start = millis(); g_last = g_start;
      while(millis() - g_start < GRIPPER_DOWN_TIME) {
          checkCommand();
          if(sysState == MANUAL_MODE || sysState == E_STOP || sysState == ABORTED) {
              unsigned long dt = millis() - g_last;
              if(gripper_pos_ms > dt) gripper_pos_ms -= dt; else gripper_pos_ms = 0;
              stopAllMotors(); return;
          }
          while(sysState == PAUSED) {
              unsigned long p=millis(); while(sysState==PAUSED) checkCommand();
              unsigned long d = millis()-p; g_start += d; g_last += d;
          }
          unsigned long now = millis(); unsigned long dt = now - g_last;
          if(gripper_pos_ms > dt) gripper_pos_ms -= dt; else gripper_pos_ms = 0;
          g_last = now;
      }
      digitalWrite(GRIPPER_IN3, LOW); digitalWrite(GRIPPER_IN4, LOW); analogWrite(GRIPPER_ENB, 0);
      gripper_pos_ms = 0; // 디폴트 상태이므로 0으로 확정
      pausableDelay(STABILIZE_DELAY);
     
      resetTrackingData();
      sysState = IDLE;
      Serial.println("\n✅ ALL_DONE : 불량 배출 완료");
      printMainMenu();
    }
  }
}