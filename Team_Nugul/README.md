## 1. 프로젝트 개요

- 팀명: NUGUL
- 팀원: 정지훈, 정찬욱, 안상균
- Arduino Board : Arduino Uno
- ROS2 환경 : ROS2 Humble / Turtlebot3 Raspberry Pi
- 통신 방식 : USB Serial
- Baudrate : 115200
### 프로젝트 목표

- Arduino에서 센서값을 읽는다.
- Arduino가 센서 데이터를 바이너리 패킷으로 ROS 2 브릿지 노드에 전송한다.
- ROS 2 브릿지 노드는 센서 데이터를 ROS 2 토픽으로 발행한다.
- ROS 2 토픽 명령을 Arduino로 전송하여 출력 모듈을 제어한다.

## 2. 팀원

| 이름 | 역할 | 담당 작업 |
|---|---|---|
| 정지훈 | Arduino / 하드웨어 | Arduino 펌웨어, 패킷 송수신, README 정리 |
| 정찬욱 | ROS 2 / 문서 | ROS 2 브릿지 노드, 토픽 설계, README 정리 |
| 안상균 | ROS 2 / 문서 | 동영상 촬영, 센서 배선 |
## 3.사용 센서

| 번호 | 모듈 이름 | 구분 | 용도 |
|---:|---|---|---|
| 3 | 온도센서 모듈 | 입력 센서 | 온도 측정 |
| 22 | 볼 스위치 모듈 | 입력 센서 | 기울기 측정 |
| 28 | 2색 소형 LED | 출력 모듈 | R,G,O 점등|
## 4. 하드웨어 구조

### 4.1 온도센서 모듈

| 항목 | 내용 |
|---|---|
| 구분 | 입력 센서 |
| 동작 전압 | 3.3V |
| 출력 방식 | Analog |
| 핀 구조 | VCC(+), GND(-), S(AO)|
| 주요 부품 | 비교기, 가변저항, |
| Arduino 연결 | AO → A0 |
| 주의사항 | |

### 4.2 볼스위치 모듈

| 항목 | 내용 |
|---|---|
| 구분 | 입력 센서 |
| 동작 전압 | 3.3V ~ 5V |
| 출력 방식 | Analog/Digital |
| 핀 구조 | VCC(+), GND(-), S(AO) |
| Arduino 연결 | AO → A1 |
| 주의사항 | 디지털 핀으로 읽을 시 digitalRead() 사용, 아날로그 시 analogRead() 사용 |

### 4.3 2색 미니 LED 모듈

| 항목 | 내용 |
|---|---|
| 구분 | 출력 모듈 |
| 동작 전압 | 3.3V ~ 5V |
| 입력 방식 | Digital(PWM) |
| 핀 구조 | -, R, G |
| Arduino 연결 | R → D10, G → D11 |
| 제어 방식 | HIGH/LOW |
| 주의사항 | 저항이 없어 출력값 최대로 할 시 쇼트 발생  |

## 5. 배선 연결표

| 모듈 | VCC | GND | Signal | Arduino Pin |
|---|---|---|---|---|
| 온도센서 모듈 | 5V | GND | S |  A0 |
| 볼스위치 모듈 | 5V | GND | S |  A1 |
| 2색 미니 LED 모듈 | X | GND | S1,S2 | D10,D11 |

### 배선도

![wiring_diagram](hardware/wiring_diagram.png)

### 연결 주의사항

- 모든 GND는 Arduino GND와 공통으로 연결한다.
- 3.3V 전용 센서는 5V에 직접 연결하지 않는다.
- 아날로그 출력은 A0, A1 등 아날로그 핀에 연결한다.
- 디지털 입력/출력은 D10, D11 등 디지털 핀에 연결한다.
- Arduino와 TurtleBot3 또는 PC는 USB Serial로 연결한다.
- 2색 LED 작동시 최대 출력일 경우 쇼트 발생함으로 저항을 달거나 출력값을 낮춰준다.
- 온도 센서는 발열이 있는 센서는 발열이 있는 센서와는 멀리 배치한다.

## 6. 통신 프로토콜

본 프로젝트는 문자열 기반 Serial.println() 방식이 아니라, Serial.write() 기반 바이너리 패킷 통신을 사용한다.

### 6.1 기본 패킷 구조

| 필드 | 크기 | 설명 |
|---|---:|---|
| Start | 3 bytes | 0xAA 0xAA 0xAA |
| Packet ID | 1 byte | 0x31(상태),0x41(LED),0x7F(PING) |
| Length | 1 byte | 7 bytes |
| Sequence | 1 byte | 0~255 |
| Payload | 7 bytes | 온도센서[0~3],볼 스위치[4],2색 미니 LED 센서 [5,6] |
| Checksum | 1 byte | 오류 검출 |
| End | 2 bytes | 0xAA 0xEE |

### 6.2 전체 패킷 길이

Total Length = 9 + Payload Length = 17bytes

### 6.3 Checksum 계산 방식

```cpp
checksum = (packet_id + length + sequence + payload_sum) & 0xFF;
```

## 7. ROS 2 토픽

ROS 2에서 publish 또는 subscribe할 토픽을 정의합니다.

## 7. ROS 2 토픽

| 구분 | 토픽 이름 | 메시지 타입 | 방향 | 설명 |
|---|---|---|---|---|
| Publish | /sensor_bridge/temperature | std_msgs/msg/float32 | Arduino → ROS 2 | 온도 센서 측정 여부 발행 |
| Publish | /sensor_bridge/tilt_state | std_msgs/msg/Bool | Arduino → ROS 2 | 볼 스위치 센서 기울기 상태 발행 |
| Publish | /sensor_bridge/led_r_state | std_msgs/msg/UInt8| Arduino → ROS 2 | r 출력값 발행 |
| Publish | /sensor_bridge/led_g_state | std_msgs/msg/UInt8| Arduino → ROS 2 | g 출력값 발행 |
| Subscribe | /sensor_bridge/rgb_cmd | std_msgs/msg/ColorRGBA | ROS 2 → Arduino | 아두이노의 현재 RGB LED 상태 수신 |

### Packet ID 정의

| Packet ID | 방향 | 이름 | Payload 구조 | Length | ROS 2 토픽 |
|---|---|---|---|---:|---|
| 0x31 | Arduino → ROS 2 | PKT_SENSOR_STATE | uint8_t temp, uint8_t tilt, uint8_t r, uint8_t g | 7 | /sensor_bridge/temperature <br> /sensor_bridge/tilt_state <br> /sensor_bridge/led_r_state <br> /sensor_bridge/led_g_state |
| 0x41 | Arduino → ROS 2 | PKT_SET_2COLOR_LED | uint8_t r,uint8_t g | 2 | /sensor_bridge/rgb_cmd |
| 0x7F | 양방향 | PKT_PING | none | 0 | (통신 연결 확인용) |

Arduino firmware의 Packet ID와 ROS 2 bridge node의 Packet ID는 반드시 같아야 한다.

## 8. 빌드 방법

### 8.1 워크스페이스 이동
```
cd ~/turtlebot3_ws
```
### 8.2 패키지 빌드
```
colcon build --packages-select nugul_sensor_bridge

source install/setup.bash
```
```
`package.xml`에는 아래 항목이 반드시 있어야 합니다.
 <export>
   <build_type>ament_cmake</build_type>
 </export>
```
## 9. 실행 방법

### 9.1 Arduino 연결 확인
```
ls /dev/ttyACM1*
ls /dev/ttyACM0*
```

### 9.2 시리얼 권한 설정
```
sudo usermod -aG dialout $USER
```
### 9.3 ROS2 브릿지 노드 실행
```
ros2 run nugul_sensor_bridge nugul_sensor_bridge
```

## 10. 테스트 방법

센서 입력, 토픽 발행, 명령 구독, 출력 모듈 제어 테스트 방법을 작성합니다.

### 10.1 토픽 목록 확인
```
ros2 topic list
```

### 10.2 온도 센서값 확인
```
ros2 topic echo /sensor_bridge/temperature
```

### 10.3 기울기 상태 확인
```
ros2 topic echo /sensor_bridge/tilt_state
```

## 10.4  2색 미니 LED 명령
### 빨강
```
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.005, g: 0.0, b: 0.0, a: 1.0}"
```
### 초록
```
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.0, g: 0.005, b: 0.0, a: 1.0}"
```
### 주황
```
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.005, g: 0.005, b: 0.0, a: 1.0}"
```

### LED OFF 명령
```
ros2 topic pub --once /sensor_bridge/rgb_cmd std_msgs/msg/ColorRGBA "{r: 0.0, g: 0.0, b: 0.0, a: 1.0}"
```
### 10.6 테스트 계획표

| 테스트 항목 | 확인 내용 | 통과 기준 |
|---|---|---|
| 센서 단독 테스트 | Arduino에서 센서값 확인 | 값이 정상적으로 변화 |
| 배선 테스트 | VCC/GND/Signal 확인 | 센서 오동작 없음 |
| 패킷 송신 테스트 | Arduino Serial.write 확인 | Start/End/Length 정상 |
| ROS 2 수신 테스트 | 브릿지 노드 실행 | 패킷 파싱 성공 |
| Topic Publish 테스트 | ros2 topic echo | 센서값 출력 |
| Topic Subscribe 테스트 | ros2 topic pub | 출력 모듈 동작 |

## 11. 문제 해결

| 문제 | 원인 | 해결 방법 |
|---|---|---|
| `/dev/ttyACM0`가 보이지 않음 | Arduino 연결 불량 또는 케이블 문제 | USB 케이블 교체, 포트 재확인 |
| Permission denied 발생 | dialout 권한 없음 | `sudo usermod -aG dialout $USER` 실행 후 재부팅 |
| 센서값이 변하지 않음 | 배선 오류 또는 핀 번호 오류 | VCC/GND/Signal 연결 재확인 |
| 패킷 파싱 실패 | Start/End byte 불일치 | Arduino와 ROS 2의 패킷 구조 비교 |
| Checksum 오류 | 계산 방식 불일치 | 양쪽 checksum 계산 코드 통일 |
| 토픽이 보이지 않음 | 노드 실행 실패 | `ros2 node list`, `ros2 topic list` 확인 |
| 출력 모듈이 동작하지 않음 | Packet ID 또는 Payload 오류 | `/cmd/...` 토픽과 Arduino 명령 파싱 확인 |
| 온도 값 오류| 배선 또는 핀 장착 오류| 5V가 아닌 3.3V에 장착|

## 12. 실행 결과

### 12.1 ros2 topic list 결과

```
/sensor_bridge/led_g_state
/sensor_bridge/led_merged_color
/sensor_bridge/led_r_state
/sensor_bridge/rgb_cmd
/sensor_bridge/rx_sequence
/sensor_bridge/temperature
/sensor_bridge/tilt_state
```
### 12.2 온도 센서 출력 결과
```
data: 20.805999755859375
---
data: 20.718292236328125
---
data: 42.126678466796875
---
data: 40.049407958984375
```

### 12.3 볼 스위치 센서 출력 결과
```
data: true
---
data: true
---
data: false
---
data: false
```
### 12.3 2색 미니 led 출력 결과
### 빨강
```
LED R: 1/255, G: 0/255
```
### 초록
```
LED R: 0/255, G: 1/255
```
### 주황
```
LED R: 1/255, G: 1/255
```
## 13. Arduino Firmware 구조

Arduino firmware는 다음 기능을 수행한다.

1. 센서 핀 (온도, 볼 스위치) 및 출력 핀(2색 미니 led)초기화
2. 센서값 읽기
3. Payload 생성
4. Serial.write() 기반 바이너리 패킷 송신
5. ROS 2 명령 패킷 수신
6. 명령 패킷 파싱
7. 출력 모듈 제어

### 주요 함수
```cpp
// 데이터 훼손 여부를 판별하기 위한 체크섬 계산
uint8_t calcChecksum(uint8_t packet_id,
                     uint8_t length,
                     uint8_t sequence,
                     const uint8_t *payload);

// 바이너리 프로토콜 구조에 맞춰 실제 시리얼 포트로 데이터 전송
void sendPacket(uint8_t packet_id,
                const uint8_t *payload,
                uint8_t length);

// 현재 센서 상태를 배열(Payload)로 묶어 송신 준비
void sendSensorState();

// 1바이트씩 들어오는 수신 데이터를 State Machine 방식으로 파싱
void parseByte(uint8_t byte_in);

// 파싱이 완료된 명령 패킷을 분석하여 RGB LED 제어 등 실제 동작 수행
void handlePacket(uint8_t packet_id,
                  uint8_t length,
                  uint8_t sequence,
                  const uint8_t *payload);
```

## 14. ROS 2 Sensor Bridge Node 구조

ROS 2 브릿지 노드는 다음 기능을 수행한다.
1. 시리얼 포트 열기
2. 수신 버퍼 관리
3. Start bytes 탐색
4. Length 기반 전체 패킷 길이 계산
5. End bytes 확인
6. Checksum 검증
7. Packet ID 분기 처리
8. Payload를 센서값으로 변환
9. ROS 2 토픽 publish
10. ROS 2 토픽 subscribe
11. Arduino 명령 패킷 송신

## 패키지 구조

```text
├── nugul_sensor_bridge
│   ├── __init__.py
│   └── nugul_sensor_bridge.py
├── package.xml
├── resource
│   └── nugul_sensor_bridge
├── setup.cfg
├── setup.py
└── test
    ├── test_copyright.py
    ├── test_flake8.py
    └── test_pep257.py
```
## 16. 최종 제출물

```text
├── firmware
│   └── nugul_sensor_bridge
│       └── nugul_sensor_bridge.ino
├── hardware
│   ├── 20260702.jpg
│   └── wiring_diagram.png
├── ros2_package
│   └── nugul_sensor_bridge
│       ├── nugul_sensor_bridge
│       │   ├── __init__.py
│       │   └── nugul_sensor_bridge.py
│       ├── package.xml
│       ├── README.md
│       ├── resource
│       │   └── nugul_sensor_bridge
│       ├── setup.cfg
│       └── setup.py
├── test
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
└── video
    └── 20260702-1080P30.mp4
```