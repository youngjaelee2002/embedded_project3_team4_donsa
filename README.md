# 스마트 돈사 지킴이 (Smart Pig-Barn Guard)

**FreeRTOS 기반 모형 돈사 안전 감시와 기침 위치 추정 시스템**

경희대학교 전자공학과 · 임베디드시스템및설계 Project 3 · 4조

Zybo Z7-20, NUCLEO-F103RB, Arduino Uno 세 보드에서 **FreeRTOS 태스크 20개**가 동작하며,
돈사 모형에서 다음 일을 동시에 처리합니다.

- **기침 감지와 위치 추정**: 마이크 3개로 기침 소리를 받아 CNN으로 기침 여부를 판별하고, 도달 시간차로 6개 구역 중 어디서 났는지 추정
- **개체 연결**: 카메라로 돼지 모형의 번호 카드를 읽어, 기침 위치에서 가장 가까운 개체 번호를 연결
- **화재·환경 경보**: 불꽃, 모터 과열, 가스, 온습도, 수위, 정전을 감시하고 팬 정지와 현장 경보 수행

<p align="center"><img src="docs/images/camera_card_3.png" width="400"><br>
<sub>Zybo가 직접 받은 카메라 영상 (320×240). 번호 카드 1~6을 숫자 CNN으로 판독</sub></p>

---

## 시스템 구성

```
      마이크 ×3 (I2S)     OV7670 카메라
             │                 │
   ┌─────────▼─────────────────▼──────────┐        ┌──────────────┐
   │ Zybo Z7-20                           │  UART  │   PC 뷰어     │
   │  PL : 마이크 3채널 동시 수신, 카메라  │───────▶│ (상태·지도·   │
   │       직접 수신, AXI DMA             │        │  태스크 통계) │
   │  PS : FreeRTOS 13 tasks              │        └──────────────┘
   │       기침 CNN, 구역 추정, 카드 판독, │
   │       종합 판단, 경보                 │
   └──────┬───────────────────┬───────────┘
   UART + │ 긴급 GPIO          │ UART (레벨 변환)
   ┌──────▼──────────┐   ┌────▼─────────────────┐
   │ NUCLEO-F103RB   │   │ Arduino Uno          │
   │ 현장 제어 (5)    │   │ 현장 패널 (2)         │
   │ 불꽃·모터 온도·  │   │ 가스(MQ-5)·수위·정전, │
   │ 온습도, 팬 릴레이│   │ LED·부저·확인 버튼    │
   └─────────────────┘   └──────────────────────┘
```

| 보드 | 역할 | 연결 장치 |
|---|---|---|
| **Zybo Z7-20** | 판단: 음향·영상·센서 정보를 합쳐 경보 결정 | INMP441 ×3, OV7670, PC 뷰어 |
| **NUCLEO-F103RB** | 반사 신경: 불꽃 + 모터 과열이면 Zybo를 기다리지 않고 팬 정지 | 불꽃 센서, DS18B20, DHT11, 팬 릴레이, 버튼 |
| **Arduino Uno** | 비상벨: Zybo가 멈춰도 단독으로 경보, 경보 확인과 수동 환기 요청 | MQ-5, 수위, 정전 감지, LED, 부저, 버튼 |

보드 간 통신은 UART 115200 bps, 프레임은 `0xA5 | 유형 | 순번 | 길이 | 데이터 | CRC-8` 형식입니다.
팬 정지와 경보 명령은 응답(ACK)을 확인하고 최대 3회 재전송합니다.

---

## 왜 FreeRTOS인가

Zybo의 CPU 하나에서 **오래 걸리는 작업**(기침 CNN 1회 약 62 ms, 영상 처리)과
**늦으면 안 되는 작업**(화재 판정, 팬 정지, 경보)이 함께 돌아갑니다.
Nucleo에서도 모터 온도 변환에 약 760 ms가 걸리는 동안 버튼은 10 ms마다 확인해야 하고, 불꽃 신호는 예고 없이 들어옵니다.

슈퍼루프로 만들면 급한 일도 루프 차례를 기다려야 해서, **가장 바쁠 때 응답이 크게 늦어집니다.**
FreeRTOS에서는 인터럽트가 이벤트만 넘기면 우선순위가 높은 안전 태스크가 분석 작업을 **선점**해서 먼저 실행됩니다.

> FreeRTOS가 바꾸는 건 평균 속도가 아니라, **바쁠 때의 최악 지연**입니다.

### 측정 결과: FreeRTOS vs 슈퍼루프 (NUCLEO-F103RB)

같은 보드에서 45 ms마다 30 ms 걸리는 대기 작업을 걸어두고, 모의 불꽃 인터럽트를 방식별로 30회 발생시켜
**인터럽트 진입 → 릴레이 OFF 명령**까지의 시간을 64 MHz 사이클 카운터로 측정했습니다.

| 방식 | 중앙값 | P95 | 최대 |
|---|---|---|---|
| 슈퍼루프 | 20.030 ms | 35.030 ms | 56.028 ms |
| **FreeRTOS** | **5.037 ms** | **5.041 ms** | **5.041 ms** |

FreeRTOS의 P95 지연은 슈퍼루프보다 **85.6% 짧았고**, 무엇보다 부하와 관계없이 **거의 일정**했습니다.
(5 ms는 불꽃 입력을 다시 확인하는 디바운스 시간입니다.) 측정 코드는 [`experiments/nucleo_latency_AB`](experiments/nucleo_latency_AB)에 있습니다.

---

## 태스크 우선순위 설계

우선순위는 **"이 일이 늦으면 무슨 일이 생기나"** 하나의 기준으로 정했습니다. 숫자는 같은 보드 안에서만 비교합니다.

**Zybo (13 tasks)**

| 우선순위 | 태스크 | 늦어지면 |
|---|---|---|
| 7 | `alarm` | 판정이 끝났는데 경보 핀과 현장 통보가 늦어짐 |
| 6 | `event`, `commtx`, `watchdog` | 화재 판정, 팬 정지 명령, 통신 장애 확인이 늦어짐 |
| 5 | `audio`, `video`, `sensor` | 음향 블록을 놓치거나 카드 좌표·가스 값이 오래됨 |
| 4 | `cnn`, `fusion` | 기침 분류와 구역별 횟수 갱신만 늦어짐 (분석 중에도 상위 태스크가 선점) |
| 3 / 2 | `commrx` / `display` | 일반 표시와 수동 환기 반영이 늦어짐 |
| 1 | `log`, `record` | 기록만 늦어짐 |

**Nucleo (5 tasks)**: `safety` 6 > `fan` 5 > `comm` 4 > `env` 2 > `monitor` 1
**Uno (2 tasks)**: `commTask` 3 > `panelTask` 2

### 사용한 FreeRTOS 기능

| 기능 | 사용처 |
|---|---|
| 선점형 우선순위 스케줄링 | 경보 > 판정·전송 > 수집 > 분석 > 표시 > 기록 |
| Task notification | UART·DMA·EXTI 인터럽트 → 태스크 깨우기, 경보 비트 전달 |
| Message buffer | 긴급 패킷을 인터럽트에서 바로 `event` 태스크로 (일반 수신과 분리) |
| Queue / Queue set | 보드 간 명령, 로그 전달, `fusion`이 기침·환경 정보를 함께 대기 |
| Binary semaphore | `windowReady`(음향 창 완성 → CNN), 불꽃·버튼 ISR → 태스크 |
| Counting semaphore | `cnnSlots`: CNN 입력 버퍼의 중복 사용 제한 |
| Mutex (priority inheritance) | `cardLock`(카드 좌표), `bigLock`(영상·CNN 공유 버퍼), `printLock` |
| Event group | 시스템 상태 비트, 부팅 시 `xEventGroupSync`로 태스크 동시 출발 |
| Software timer | Uno의 Zybo heartbeat 감시(one-shot, 2초), Nucleo 상태 보고 주기(auto-reload) |
| vTaskSuspend / Resume | `record`는 평소 정지, 화재·화재 의심 이벤트에서 재개 |
| Run-time stats, stack high-water mark | PC 뷰어에 태스크별 CPU 사용률과 스택 여유 표시 |

---

## 주요 동작

**화재 판정**: 불꽃, 모터 과열(45 °C), 가스(MQ-5) 중 1개면 **화재 의심**, 2개 이상이면 **화재**로 판정하고 팬 정지와 현장 경보를 요청합니다.
불꽃과 과열이 함께 오면 Nucleo가 현장에서 먼저 팬을 멈춥니다. 오경보로 팬이 꺼지면 오히려 돼지가 위험해지기 때문에, 강한 조치는 두 조건이 겹칠 때만 합니다.

**기침 위치와 개체 연결**
1. 1초 음향마다 CNN 점수가 0.30 이상이면 기침
2. 세 마이크 쌍의 정규화 상관으로 6구역 중 위치 추정. 점수가 낮거나 1·2위 차이가 작으면 **위치 보류** (틀린 구역보다 "모름"을 택함)
3. 추정 지점에서 20 cm 안, 3초 이내에 읽은 번호 카드와 연결
4. 같은 구역에서 15초 안에 기침이 2번이면 반복 기침 알림

---

## 결과 요약

| 항목 | 결과 |
|---|---|
| 긴급 처리 (Nucleo) | 릴레이 OFF 명령 P95 35.030 → **5.041 ms** (85.6% 감소) |
| 기침 CNN | 보드에서 1초 입력당 1회 약 62 ms |
| 번호 카드 판독 | PC 시험 58/58, 보드 연속 판독 85/88, **잘못된 번호 0건** |
| 구역 추정 (시뮬레이션) | 6구역 정답 90~97%, 오답 0% (나머지는 보류) |
| 실제 시연 | 기침 14건 중 7건 구역 확정, 반복 기침 알림 2회 |
| Zybo CPU 여유 | 카메라와 CNN을 함께 실행해도 IDLE 약 80% |
| FPGA 타이밍 | WNS +0.567 ns, WHS +0.011 ns (위반 없음) |

**한계**: 기침 음원은 실제 돼지 기침 대신 사람 기침(ESC-50 기반 학습)을 스피커로 재생했습니다.
실제 모형에서는 반사와 스피커 방향성 때문에 위치 보류 비율이 시뮬레이션보다 높았습니다.

---

## 폴더 구조

```
├── zybo/v5/              Zybo PS 펌웨어 (FreeRTOS, 기침 CNN, 구역 추정, 카드 판독)
├── zybo/tools/           Vitis 빌드·디버그 스크립트
├── hw/                   PL 설계 (Vivado build.tcl, 핀 제약, RTL: 마이크·카메라 수신)
├── hw_out/               Vitis 플랫폼용 XSA, 타이머 DTSI
├── nucleo/               NUCLEO-F103RB 펌웨어 (FreeRTOS)
├── uno/donsa_uno/        Arduino Uno 펌웨어 (Arduino_FreeRTOS)
├── common/               세 보드 공통 통신 프레임 정의
├── tools/donsa_viewer.py PC 관제 뷰어 (pygame)
├── fw/                   바로 올릴 수 있는 빌드 결과 (.bit / .elf / .bin)
├── tests/                PC 시뮬레이션(구역·시간차·CNN), RTL 테스트벤치
├── experiments/nucleo_latency_AB/   FreeRTOS vs 슈퍼루프 지연 비교 실험
└── docs/                 카메라 배선, 가이드, 이미지
```

## 실행 방법

**필요한 것**: Vitis 2025.2, Python 3 (`pip install -r requirements.txt`), Arduino IDE (Arduino_FreeRTOS 라이브러리)

1. **Nucleo**: `fw/donsa_nucleo.bin`을 `NODE_F103RB` 드라이브에 복사
2. **Uno**: `uno/donsa_uno`를 Arduino IDE로 업로드 (업로드할 때는 D0/D1 선을 분리)
3. **Zybo**: 전원을 껐다 켠 뒤 `run_v5.cmd [COM포트]` 실행 → 비트스트림과 펌웨어를 올리고 PC 뷰어가 열림
4. 다시 빌드하려면 `build_pl_direct.cmd` (PL), `build_v5.cmd` (PS)

카메라 배선은 [`docs/camera_wiring.txt`](docs/camera_wiring.txt)를 참고하세요.

> 개발에 쓴 Zybo 보드는 DDR 바이트 레인 하나에 쓰기 오류가 있어 **DDR을 16비트 모드**로 초기화합니다 (`fw/ps7_init_ddr16.tcl`).
> 정상 보드에서는 일반 초기화 스크립트로 바꿔도 됩니다.
