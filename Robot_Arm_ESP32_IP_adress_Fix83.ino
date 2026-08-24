#include <WiFi.h>
#include <ESP32Servo.h>

// =====================================
// Wi-Fi
// =====================================

const char* ssid = "GD_G_5G-1";
const char* password = "ggggggggg";

// =====================================
// ★ 고정 IP 추가
// =====================================

IPAddress local_IP(192, 168, 0, 83);
IPAddress gateway(192, 168, 0, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(8, 8, 8, 8);


// Python과 같은 포트
const int SERVER_PORT = 5000;

WiFiServer server(SERVER_PORT);


// =====================================
// 로봇팔 서보 핀
// =====================================

const int BASE_PIN = 25;
const int SHOULDER_PIN = 26;
const int UPPERARM_PIN = 27;
const int FOREARM_PIN = 14;


// =====================================
// Servo
// =====================================

Servo baseServo;
Servo shoulderServo;
Servo upperarmServo;
Servo forearmServo;


// =====================================
// 현재 각도
// =====================================

int currentBase = 90;
int currentShoulder = 90;
int currentUpperarm = 90;
int currentForearm = 90;


// =====================================
// 목표 각도
// =====================================

int targetBase = 90;
int targetShoulder = 90;
int targetUpperarm = 90;
int targetForearm = 90;


// Python 속도 1~100
int robotSpeed = 50;

unsigned long lastServoUpdate = 0;


// =====================================
// 한 단계씩 이동
// =====================================

int moveOneStep(int currentAngle, int targetAngle)
{
  if (currentAngle < targetAngle)
  {
    currentAngle++;
  }
  else if (currentAngle > targetAngle)
  {
    currentAngle--;
  }

  return currentAngle;
}


// =====================================
// 부드럽게 서보 이동
// =====================================

void updateServos()
{
  // speed 1 = 느림
  // speed 100 = 빠름

  unsigned long interval =
    map(
      constrain(robotSpeed, 1, 100),
      1,
      100,
      40,
      2
    );


  if (millis() - lastServoUpdate < interval)
  {
    return;
  }

  lastServoUpdate = millis();


  currentBase =
    moveOneStep(
      currentBase,
      targetBase
    );

  currentShoulder =
    moveOneStep(
      currentShoulder,
      targetShoulder
    );

  currentUpperarm =
    moveOneStep(
      currentUpperarm,
      targetUpperarm
    );

  currentForearm =
    moveOneStep(
      currentForearm,
      targetForearm
    );


  baseServo.write(currentBase);
  shoulderServo.write(currentShoulder);
  upperarmServo.write(currentUpperarm);
  forearmServo.write(currentForearm);
}


// =====================================
// Python 명령 해석
//
// 예:
// a90b100c80d70es50f
// =====================================

void parseCommand(String command)
{
  command.trim();


  int base;
  int shoulder;
  int upperarm;
  int forearm;
  int speedValue;


  int matched =
    sscanf(
      command.c_str(),
      "a%db%dc%dd%des%df",
      &base,
      &shoulder,
      &upperarm,
      &forearm,
      &speedValue
    );


  if (matched == 5)
  {
    targetBase =
      constrain(
        base,
        0,
        180
      );

    targetShoulder =
      constrain(
        shoulder,
        0,
        180
      );

    targetUpperarm =
      constrain(
        upperarm,
        0,
        180
      );

    targetForearm =
      constrain(
        forearm,
        0,
        180
      );

    robotSpeed =
      constrain(
        speedValue,
        1,
        100
      );


    Serial.println("==========");

    Serial.print("Base : ");
    Serial.println(targetBase);

    Serial.print("Shoulder : ");
    Serial.println(targetShoulder);

    Serial.print("Upperarm : ");
    Serial.println(targetUpperarm);

    Serial.print("Forearm : ");
    Serial.println(targetForearm);

    Serial.print("Speed : ");
    Serial.println(robotSpeed);
  }

  else
  {
    Serial.print("잘못된 명령 : ");
    Serial.println(command);
  }
}


// =====================================
// setup
// =====================================

void setup()
{
  Serial.begin(9600);


  // =====================================
  // Servo 설정
  // =====================================

  baseServo.setPeriodHertz(50);
  shoulderServo.setPeriodHertz(50);
  upperarmServo.setPeriodHertz(50);
  forearmServo.setPeriodHertz(50);


  baseServo.attach(
    BASE_PIN,
    500,
    2400
  );

  shoulderServo.attach(
    SHOULDER_PIN,
    500,
    2400
  );

  upperarmServo.attach(
    UPPERARM_PIN,
    500,
    2400
  );

  forearmServo.attach(
    FOREARM_PIN,
    500,
    2400
  );


  // 시작 자세
  baseServo.write(90);
  shoulderServo.write(90);
  upperarmServo.write(90);
  forearmServo.write(90);


  // =====================================
  // Wi-Fi
  // =====================================

  WiFi.mode(WIFI_STA);


  // =====================================
  // ★ 고정 IP 설정 추가
  // 반드시 WiFi.begin() 전에 실행
  // =====================================

  if (!WiFi.config(
        local_IP,
        gateway,
        subnet,
        dns
      ))
  {
    Serial.println("고정 IP 설정 실패");
  }


  WiFi.begin(
    ssid,
    password
  );


  Serial.print("WiFi 연결 중");


  while (
    WiFi.status() != WL_CONNECTED
  )
  {
    delay(500);

    Serial.print(".");
  }


  Serial.println();

  Serial.println("WiFi 연결 성공");


  Serial.print("ESP32 IP : ");

  Serial.println(
    WiFi.localIP()
  );


  Serial.print("Gateway : ");

  Serial.println(
    WiFi.gatewayIP()
  );


  // =====================================
  // TCP 5000 서버 시작
  // =====================================

  server.begin();


  Serial.print("TCP 서버 시작 PORT : ");

  Serial.println(
    SERVER_PORT
  );
}


// =====================================
// loop
// =====================================

void loop()
{
  // 서보는 계속 업데이트
  updateServos();


  // PC Python 연결 확인
  WiFiClient client =
    server.available();


  if (client)
  {
    Serial.println("Python GUI 연결됨");


    String command = "";


    while (client.connected())
    {
      updateServos();


      while (client.available())
      {
        char c =
          client.read();


        // Python 명령 끝
        if (c == '\n')
        {
          if (command.length() > 0)
          {
            parseCommand(command);

            command = "";
          }
        }

        else if (c != '\r')
        {
          command += c;
        }
      }


      delay(1);
    }


    client.stop();

    Serial.println("Python GUI 연결 해제");
  }
}
