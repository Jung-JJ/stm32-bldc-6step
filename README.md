# STM32 BLDC 6-Step

## 프로젝트 소개

NUCLEO-F103RB로 BLDC 모터의 속도와 위치를 제어하는 6-Step 펌웨어입니다.
SimpleFOC 라이브러리는 쓰지 않고 엔코더 기반 정류, 속도 PI, 위치 제어를 직접 작성했습니다.
같은 모터를 전류로 제어한 [FOC 프로젝트](https://github.com/Jung-JJ/stm32-bldc-foc)와 비교하려고 만들었습니다.

![제어 구조](docs/structure.png)

전체 개발 과정과 시험 데이터는 개발 보고서([Word](docs/Report.docx), [PDF](docs/Report.pdf))에 있습니다.

## 동작 영상

<a href="https://youtu.be/gTqGmZzzCGo"><img src="docs/demo.gif" width="360"></a>

[유튜브에서 보기](https://youtu.be/gTqGmZzzCGo)

## 하드웨어

| 항목 | 부품 |
|---|---|
| MCU | NUCLEO-F103RB (72MHz) |
| 모터 드라이버 | SimpleFOC Shield v3.2 (DRV8313) |
| 엔코더 | AS5600 (I2C, 12bit) |
| 모터 | 2804 BLDC, 7극쌍, 전원 12V |

| 신호 | 타이머 |
|---|---|
| U상 PWM (20kHz) | TIM2 CH3 |
| V상 PWM (20kHz) | TIM4 CH1 |
| W상 PWM (20kHz) | TIM3 CH1 |

<img src="docs/hardware.jpg" width="420">

## 제어

| 제어 | 주기 | 내용 |
|---|---|---|
| 정류 | 약 1ms | 전기각에서 90도 앞(역방향은 뒤)에 가장 가까운 전압 벡터 선택 |
| 속도 PI | 20ms | 속도별 Kp, 5Hz 저역통과 필터, 듀티 ±5% 제한 |
| 위치 P | 20ms | 남은 거리에서 멈출 수 있는 속도로 제한 |

세 상을 모두 구동하는 3PWM 방식입니다. 한 상을 띄워 두는 120도 통전과는 다릅니다.

## 문제와 해결

### 1. PWM 세 채널의 시점이 어긋남

U, V, W가 서로 다른 타이머에서 나와서, 로직 애널라이저로 보니 켜지는 시점이 약 3.3μs씩 밀려 있었습니다.
TIM2를 마스터로 두고 TIM3와 TIM4가 TIM2의 시작 신호를 받아 함께 시작하게 했습니다.

![PWM 동기화 전후](docs/pwm_sync.png)

### 2. 저속에서 속도가 흔들림

Kp 0.10에서 100RPM은 평균 오차가 0.9RPM인데 40RPM은 7.6RPM이었습니다.
Kp만 0.05로 낮춰 다시 측정하니 저속은 0.05, 80RPM 이상은 0.10이 좋았습니다.
60RPM 이하는 0.05, 80RPM 이상은 0.10을 쓰고 그 사이는 비례해서 바꿨습니다.

![40RPM에서 Kp에 따른 속도](docs/speed_40rpm.png)

### 3. 목표 위치를 지나침

위치 Kp가 8이라 5도가 남을 때까지 최대 속도로 달려서, 멈출 거리가 부족했습니다.
남은 거리에서 멈출 수 있는 속도를 계산해 상한으로 썼습니다.

```
목표 속도(RPM) = min(8 × |오차|, 80, √(120 × |오차| / 3))
```

![위치 응답](docs/position.png)

### 4. 켤 때마다 정렬하느라 모터가 움직임

기준각과 엔코더 방향을 Flash 마지막 1KB에 저장했습니다. CRC32로 값을 확인하고, 맞지 않으면 다시 정렬합니다.

## 결과

무부하, 각 조건 1회 시험입니다.

| 항목 | 고치기 전 | 고친 뒤 |
|---|---|---|
| 40RPM 평균 오차 | 7.6RPM | 4.6RPM |
| 위치 오버슈트 | 2.81도 | 0.62도 |
| ±0.5도 정착 시간 | 1.75초 | 0.87초 |

위치 시험은 이동 거리(138도, 164도)와 최대 속도(40RPM, 80RPM)가 서로 달랐습니다.
역방향도 -40~-100RPM에서 평균 속도가 목표와 0.1RPM 안으로 맞았습니다.

6-Step은 전류를 재지 않아 토크를 직접 제어하지 못합니다. 이 부분은 전류 센서를 쓰는 FOC로 이어서 개발했습니다.

## 폴더

```
Core/Src/main.c               초기화, 정렬, 위치와 속도 제어, 오류 처리
Core/Src/bldc_6step.c         정류표, 전기각과 구간 계산
Core/Src/bldc_driver.c        PWM 출력, 드라이버 켜기와 끄기
Core/Src/encoder.c            AS5600 각도와 자석 상태
Core/Src/motor_speed.c        속도 계산, 저역통과 필터
Core/Src/pi_controller.c      PI, 출력 제한, 조건부 적분
Core/Src/calibration_flash.c  정렬값 저장과 검증
```

## 실행

STM32CubeIDE에서 `File > Import > Existing Projects into Workspace`로 열고 빌드합니다.
저장된 정렬값이 없으면 처음 한 번 모터가 움직입니다. 켜고 3초 뒤까지 B1 버튼을 누르고 있으면 다시 정렬합니다.
전원을 켜면 `targetPosition`(기본 90도)으로 이동하고 20초 뒤 멈춥니다.
