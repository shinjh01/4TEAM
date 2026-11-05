# 4TEAM | 라인트레이서 + 로봇암 통합 제어

> **분류:** 로봇 제어 · 임베디드 · Python GUI  
> **기존 작업 시점:** 2026-08-24 커밋 확인 (수업/제작 시작일과 다를 수 있음)  
> **상태:** 기존 원본 코드 보존 · 실제 하드웨어 재검증은 별도

## 📁 코드 바로 찾기

| 주제 | 파일 | 역할 |
|---|---|---|
| 라인트레이싱 | [Line_Tracer_Robot_Final.ino](./Line_Tracer_Robot_Final.ino) | IR 센서, 엔코더, VL53L0X 거리 센서, 모터 제어 |
| ESP32 로봇암 | [Robot_Arm_ESP32_IP_adress_Fix83.ino](./Robot_Arm_ESP32_IP_adress_Fix83.ino) | Wi-Fi/TCP 서버, 4축 서보 각도 명령, 속도 기반 점진 이동 |
| 로봇암 GUI | [robot_arm_gui_sqlite_save_arm.py](./robot_arm_gui_sqlite_save_arm.py) | Python Tkinter 제어, TCP 통신, SQLite 구동 기록 |

## 🔁 제어 흐름

`Python GUI → TCP/Wi-Fi → ESP32 → 서보 모터`  
라인트레이서: `IR/엔코더/거리 센서 → Arduino → 좌·우 모터`

## 🔧 확인할 항목

- **Arduino**: 사용하는 보드, 핀 배선, `Adafruit_VL53L0X` 라이브러리 확인
- **ESP32**: `WiFi.h`, `ESP32Servo.h` 및 실제 로컬 네트워크 설정 확인
- **Python**: `numpy`, `ikpy`, `matplotlib` 등 환경에 맞는 의존성 설치
- 해당 저장소의 ESP32 파일에는 **Wi-Fi 접속 정보가 소스에 직접 들어가 있음**. 비밀번호를 변경하고 별도 로컬 설정 파일·환경변수 방식으로 분리하는 것이 안전함. 기존 커밋 기록에도 남을 수 있음.
- 개인 PC/실물 장치별 IP·포트 및 URDF 파일 경로 확인. 실행 환경과 테스트 통과 여부는 이 저장소의 파일 목록만으로 보장되지 않음.

## 📚 학습 키워드

센서 피드백 · 인터럽트 · 비차단 제어 · TCP · 서보 속도 제어 · SQLite 로그

> 기존 코드의 파일명과 이력은 수정하거나 이동하지 않았으며, 이 문서는 탐색용 목차입니다.
