#include <Wire.h>
#include <Adafruit_VL53L0X.h>

/*
  Arduino Uno/Nano 라인트레이서
  VL53L0X 비차단 연속 측정 적용

  엔코더
  왼쪽  : D2
  오른쪽: D3

  IR 센서
  왼쪽  : D11
  오른쪽: D12

  왼쪽 모터
  A-1A: D9
  A-1B: D10

  오른쪽 모터
  B-1A: D5
  B-1B: D6

  VL53L0X
  SDA: A4
  SCL: A5

  검은색 감지: HIGH

  라인 추적
  흰색/흰색: 직진
  왼쪽 검정: 왼쪽 보정
  오른쪽 검정: 오른쪽 보정
  검정/검정: 갈림길로 판단하여 왼쪽 길 선택
*/

// =====================================
// 핀 설정
// =====================================

const byte LEFT_ENCODER_PIN  = 2;
const byte RIGHT_ENCODER_PIN = 3;

const byte MOTOR_A_1A = 9;
const byte MOTOR_A_1B = 10;

const byte MOTOR_B_1A = 5;
const byte MOTOR_B_1B = 6;

const byte LEFT_IR_PIN  = 11;
const byte RIGHT_IR_PIN = 12;

// =====================================
// 함수 사전 선언
// =====================================

void leftEncoderISR();
void rightEncoderISR();

void updateDistanceSensor();
void updateLineSensors();
void controlLineTracer();
void printRobotStatus();

void moveStraightWithEncoder();
void resetEncoderBalance();

void turnLeft();
void turnRight();

void setLeftMotor(int motorSpeed);
void setRightMotor(int motorSpeed);
void stopMotors();

// =====================================
// IR 센서 설정
// =====================================

// HIGH이면 검은색 감지
const int LINE_DETECTED = HIGH;

// IR 센서 판독 간격
// 500µs = 이론상 초당 약 2,000회 확인
const unsigned long IR_SAMPLE_INTERVAL_US = 500;

unsigned long previousIrSampleTime = 0;

int leftSensorValue  = LOW;
int rightSensorValue = LOW;

bool leftOnLine  = false;
bool rightOnLine = false;

// =====================================
// 모터 속도
// =====================================

const int FORWARD_SPEED    = 120;
const int TURN_INNER_SPEED = 70;
const int TURN_OUTER_SPEED = 156;

// 갈림길 진입 시 속도
const int FORK_INNER_SPEED = 65;
const int FORK_OUTER_SPEED = 140;

// =====================================
// 급커브 복구 설정
// =====================================

// 마지막으로 감지한 보정 방향
// -1: 왼쪽, 0: 없음, 1: 오른쪽
int lastCorrectionDirection = 0;

// 단일 센서가 선을 감지한 후 회전을 유지할 시간
const unsigned long CURVE_HOLD_MS = 120;

unsigned long lastCorrectionTime = 0;

// =====================================
// 갈림길 처리
// =====================================

// 양쪽 검은색이 이 시간 이상 지속되면 갈림길로 판단
const unsigned long FORK_DETECT_MS = 40;

// 왼쪽 길 선택을 위해 강제로 회전하는 시간
const unsigned long FORK_FORCE_MS = 420;

unsigned long bothBlackStartTime = 0;
unsigned long forkForceStartTime = 0;

bool bothBlackTiming = false;
bool forkForceActive = false;

// =====================================
// VL53L0X 거리센서
// =====================================

Adafruit_VL53L0X lox;

// 현재 코드 기준 110mm 이내에서 정지
const uint16_t OBSTACLE_STOP_MM = 110;

// 경계에서 반복 정지를 방지하기 위한 재출발 거리
const uint16_t OBSTACLE_RESUME_MM = 130;

// 연속 측정 주기
const uint16_t DISTANCE_PERIOD_MS = 40;

int distanceMm = -1;

bool distanceSensorReady = false;
bool obstacleDetected = false;

// =====================================
// 엔코더
// =====================================

volatile unsigned long leftEncoderCount  = 0;
volatile unsigned long rightEncoderCount = 0;

// =====================================
// 엔코더 속도 보정
// =====================================

const unsigned long BALANCE_INTERVAL_MS = 50;

const int BALANCE_GAIN  = 4;
const int BALANCE_LIMIT = 30;

unsigned long lastBalanceTime = 0;

unsigned long previousLeftCount  = 0;
unsigned long previousRightCount = 0;

int speedCorrection = 0;

// =====================================
// 출력 시간
// =====================================

unsigned long previousPrintTime = 0;

// =====================================
// 엔코더 인터럽트
// =====================================

void leftEncoderISR()
{
  leftEncoderCount++;
}

void rightEncoderISR()
{
  rightEncoderCount++;
}

// =====================================
// setup
// =====================================

void setup()
{
  Serial.begin(115200);

  // 모터
  pinMode(MOTOR_A_1A, OUTPUT);
  pinMode(MOTOR_A_1B, OUTPUT);

  pinMode(MOTOR_B_1A, OUTPUT);
  pinMode(MOTOR_B_1B, OUTPUT);

  // IR 센서
  pinMode(LEFT_IR_PIN, INPUT);
  pinMode(RIGHT_IR_PIN, INPUT);

  // 엔코더
  pinMode(LEFT_ENCODER_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER_PIN),
    leftEncoderISR,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENCODER_PIN),
    rightEncoderISR,
    RISING
  );

  stopMotors();

  // I2C 시작
  Wire.begin();

  Serial.println(F("VL53L0X 초기화 중"));

  /*
    HIGH_SPEED 모드:
    측정 정확도를 조금 낮추고 측정 속도를 높입니다.
    라인트레이서의 IR 판독 방해 시간을 줄이는 데 유리합니다.
  */
  if (
    !lox.begin(
      VL53L0X_I2C_ADDR,
      false,
      &Wire,
      Adafruit_VL53L0X::VL53L0X_SENSE_HIGH_SPEED
    )
  )
  {
    distanceSensorReady = false;
    obstacleDetected = true;

    Serial.println(F("VL53L0X 연결 실패"));
    Serial.println(F("모터를 정지합니다."));
  }
  else
  {
    distanceSensorReady = true;
    obstacleDetected = false;

    /*
      비차단 연속 거리 측정 시작
      loop에서 측정 완료 여부만 확인합니다.
    */
    lox.startRangeContinuous(DISTANCE_PERIOD_MS);

    Serial.println(F("VL53L0X 연결 성공"));
  }

  // 초기 IR 센서값 확인
  updateLineSensors();

  resetEncoderBalance();

  Serial.println(F("라인트레이서 시작"));
}

// =====================================
// loop
// =====================================

void loop()
{
  /*
    거리 측정 완료 여부만 확인합니다.
    기존 rangingTest()처럼 측정이 끝날 때까지 기다리지 않습니다.
  */
  updateDistanceSensor();

  /*
    0.5ms마다 IR 센서값 갱신
  */
  updateLineSensors();

  // 거리센서 초기화 실패 시 안전 정지
  if (!distanceSensorReady)
  {
    stopMotors();
    printRobotStatus();
    return;
  }

  // 장애물 감지 시 즉시 정지
  if (obstacleDetected)
  {
    stopMotors();
    resetEncoderBalance();

    // 장애물 정지 중 갈림길 상태 초기화
    forkForceActive = false;
    bothBlackTiming = false;

    printRobotStatus();
    return;
  }

  // 라인트레이서 제어
  controlLineTracer();

  // 상태 출력
  printRobotStatus();
}

// =====================================
// 비차단 거리센서 처리
// =====================================

void updateDistanceSensor()
{
  if (!distanceSensorReady)
  {
    return;
  }

  /*
    아직 측정이 완료되지 않았다면 바로 반환합니다.
    따라서 IR 센서 처리가 기다리지 않습니다.
  */
  if (!lox.isRangeComplete())
  {
    return;
  }

  uint16_t measuredDistance =
    lox.readRangeResult();

  uint8_t rangeStatus =
    lox.readRangeStatus();

  // 상태값 0이면 정상 측정
  if (rangeStatus == 0)
  {
    distanceMm = measuredDistance;

    // 장애물 정지
    if (distanceMm <= OBSTACLE_STOP_MM)
    {
      obstacleDetected = true;
    }
    // 장애물이 충분히 멀어지면 재출발
    else if (distanceMm >= OBSTACLE_RESUME_MM)
    {
      if (obstacleDetected)
      {
        resetEncoderBalance();
      }

      obstacleDetected = false;
    }

    /*
      110~130mm 구간에서는 이전 상태 유지
      경계에서 모터가 반복적으로 켜지고 꺼지는 현상 방지
    */
  }
  else
  {
    // 측정 범위 밖이면 가까운 장애물이 없는 것으로 판단
    distanceMm = -1;

    if (obstacleDetected)
    {
      resetEncoderBalance();
    }

    obstacleDetected = false;
  }
}

// =====================================
// IR 센서 고속 판독
// =====================================

void updateLineSensors()
{
  unsigned long currentMicros = micros();

  if (
    currentMicros - previousIrSampleTime
    < IR_SAMPLE_INTERVAL_US
  )
  {
    return;
  }

  previousIrSampleTime = currentMicros;

  leftSensorValue =
    digitalRead(LEFT_IR_PIN);

  rightSensorValue =
    digitalRead(RIGHT_IR_PIN);

  leftOnLine =
    (leftSensorValue == LINE_DETECTED);

  rightOnLine =
    (rightSensorValue == LINE_DETECTED);
}

// =====================================
// 라인트레이서 제어
// =====================================

void controlLineTracer()
{
  unsigned long currentTime = millis();

  // ===================================
  // 갈림길 강제 회전 진행 중
  // ===================================

  if (forkForceActive)
  {
    if (
      currentTime - forkForceStartTime
      < FORK_FORCE_MS
    )
    {
      setLeftMotor(-FORK_INNER_SPEED);
      setRightMotor(FORK_OUTER_SPEED);

      return;
    }

    // 강제 회전 종료
    forkForceActive = false;
    bothBlackTiming = false;
    bothBlackStartTime = 0;

    resetEncoderBalance();
  }

  // ===================================
  // 양쪽 모두 검은색
  // 갈림길 후보
  // ===================================

  if (leftOnLine && rightOnLine)
  {
    resetEncoderBalance();

    if (!bothBlackTiming)
    {
      bothBlackTiming = true;
      bothBlackStartTime = currentTime;
    }

    // 판정 중에도 왼쪽 방향으로 진입
    setLeftMotor(-FORK_INNER_SPEED);
    setRightMotor(FORK_OUTER_SPEED);

    // 40ms 이상 양쪽 검은색이면 갈림길 확정
    if (
      currentTime - bothBlackStartTime
      >= FORK_DETECT_MS
    )
    {
      forkForceActive = true;
      forkForceStartTime = currentTime;

      lastCorrectionDirection = -1;
      lastCorrectionTime = currentTime;
    }

    return;
  }

  // 양쪽 검은색 상태가 끝남
  bothBlackTiming = false;
  bothBlackStartTime = 0;

  // ===================================
  // 왼쪽 센서만 검은색
  // ===================================

  if (leftOnLine && !rightOnLine)
  {
    resetEncoderBalance();

    turnLeft();

    lastCorrectionDirection = -1;
    lastCorrectionTime = currentTime;

    return;
  }

  // ===================================
  // 오른쪽 센서만 검은색
  // ===================================

  if (!leftOnLine && rightOnLine)
  {
    resetEncoderBalance();

    turnRight();

    lastCorrectionDirection = 1;
    lastCorrectionTime = currentTime;

    return;
  }

  // ===================================
  // 양쪽 모두 흰색
  // ===================================

  /*
    급커브에서는 센서가 선을 감지한 직후
    잠시 양쪽 모두 흰색이 될 수 있습니다.

    최근 120ms 이내에 보정 방향이 있었다면
    바로 직진하지 않고 기존 회전을 유지합니다.
  */

  if (
    lastCorrectionDirection != 0 &&
    currentTime - lastCorrectionTime
    < CURVE_HOLD_MS
  )
  {
    resetEncoderBalance();

    if (lastCorrectionDirection < 0)
    {
      turnLeft();
    }
    else
    {
      turnRight();
    }

    return;
  }

  // 일반적인 흰색/흰색 상태는 직진
  lastCorrectionDirection = 0;

  moveStraightWithEncoder();
}

// =====================================
// 엔코더 기반 직진
// =====================================

void moveStraightWithEncoder()
{
  unsigned long currentTime = millis();

  if (
    currentTime - lastBalanceTime
    >= BALANCE_INTERVAL_MS
  )
  {
    lastBalanceTime = currentTime;

    unsigned long currentLeftCount;
    unsigned long currentRightCount;

    noInterrupts();

    currentLeftCount = leftEncoderCount;
    currentRightCount = rightEncoderCount;

    interrupts();

    long deltaLeft =
      currentLeftCount - previousLeftCount;

    long deltaRight =
      currentRightCount - previousRightCount;

    previousLeftCount = currentLeftCount;
    previousRightCount = currentRightCount;

    long error =
      deltaLeft - deltaRight;

    speedCorrection = constrain(
      error * BALANCE_GAIN,
      -BALANCE_LIMIT,
      BALANCE_LIMIT
    );
  }

  int leftSpeed =
    FORWARD_SPEED - speedCorrection;

  int rightSpeed =
    FORWARD_SPEED + speedCorrection;

  leftSpeed = constrain(
    leftSpeed,
    0,
    255
  );

  rightSpeed = constrain(
    rightSpeed,
    0,
    255
  );

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);
}

// =====================================
// 엔코더 보정 초기화
// =====================================

void resetEncoderBalance()
{
  noInterrupts();

  previousLeftCount = leftEncoderCount;
  previousRightCount = rightEncoderCount;

  interrupts();

  speedCorrection = 0;
  lastBalanceTime = millis();
}

// =====================================
// 왼쪽 회전
// =====================================

void turnLeft()
{
  // 왼쪽 바퀴 후진
  setLeftMotor(-TURN_INNER_SPEED);

  // 오른쪽 바퀴 전진
  setRightMotor(TURN_OUTER_SPEED);
}

// =====================================
// 오른쪽 회전
// =====================================

void turnRight()
{
  // 왼쪽 바퀴 전진
  setLeftMotor(TURN_OUTER_SPEED);

  // 오른쪽 바퀴 후진
  setRightMotor(-TURN_INNER_SPEED);
}

// =====================================
// 왼쪽 모터
// =====================================

void setLeftMotor(int motorSpeed)
{
  motorSpeed = constrain(
    motorSpeed,
    -255,
    255
  );

  if (motorSpeed > 0)
  {
    analogWrite(MOTOR_A_1A, 0);
    analogWrite(MOTOR_A_1B, motorSpeed);
  }
  else if (motorSpeed < 0)
  {
    analogWrite(MOTOR_A_1A, -motorSpeed);
    analogWrite(MOTOR_A_1B, 0);
  }
  else
  {
    analogWrite(MOTOR_A_1A, 0);
    analogWrite(MOTOR_A_1B, 0);
  }
}

// =====================================
// 오른쪽 모터
// =====================================

void setRightMotor(int motorSpeed)
{
  motorSpeed = constrain(
    motorSpeed,
    -255,
    255
  );

  if (motorSpeed > 0)
  {
    analogWrite(MOTOR_B_1A, motorSpeed);
    analogWrite(MOTOR_B_1B, 0);
  }
  else if (motorSpeed < 0)
  {
    analogWrite(MOTOR_B_1A, 0);
    analogWrite(MOTOR_B_1B, -motorSpeed);
  }
  else
  {
    analogWrite(MOTOR_B_1A, 0);
    analogWrite(MOTOR_B_1B, 0);
  }
}

// =====================================
// 정지
// =====================================

void stopMotors()
{
  setLeftMotor(0);
  setRightMotor(0);
}

// =====================================
// 상태 출력
// =====================================

void printRobotStatus()
{
  if (
    millis() - previousPrintTime
    < 200
  )
  {
    return;
  }

  previousPrintTime = millis();

  unsigned long leftCountCopy;
  unsigned long rightCountCopy;

  noInterrupts();

  leftCountCopy = leftEncoderCount;
  rightCountCopy = rightEncoderCount;

  interrupts();

  Serial.print(F("IR_L="));
  Serial.print(leftSensorValue);

  Serial.print(F(" IR_R="));
  Serial.print(rightSensorValue);

  Serial.print(F(" DIST="));

  if (distanceMm >= 0)
  {
    Serial.print(distanceMm);
    Serial.print(F("mm"));
  }
  else
  {
    Serial.print(F("OUT"));
  }

  Serial.print(F(" OBS="));

  if (obstacleDetected)
  {
    Serial.print(F("STOP"));
  }
  else
  {
    Serial.print(F("CLEAR"));
  }

  Serial.print(F(" FORK="));
  Serial.print(forkForceActive);

  Serial.print(F(" ENC_L="));
  Serial.print(leftCountCopy);

  Serial.print(F(" ENC_R="));
  Serial.print(rightCountCopy);

  Serial.print(F(" CORR="));
  Serial.println(speedCorrection);
}
