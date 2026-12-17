# ReMO (Resilient Mobility)

편심휠 고장 허용형 자세제어 모빌리티 — 세종대학교 기계공학과 종합설계 B, 팀 Fource

## 배선도

![ReMO 배선도 v2](docs/wiring/ReMO_wiring_v2.png)

| 파일 | 내용 |
|---|---|
| `docs/wiring/ReMO_wiring_v2.png` / `.svg` | 구동부 + 상위 제어 (Raspberry Pi 5, USB 웹캠, 2D 라이다) |
| `docs/wiring/ReMO_wiring_v2.html` | 배선도 + 연결표 (브라우저로 열기) |
| `docs/wiring/ReMO_wiring_v1_sensors.png` | 센서 시트: HC-SR04 ×3, INA219 ×4 (ESP32-CAM은 v2에서 제거) |
| `docs/wiring/ReMO_wiring_v1_drive.png` | 구동 시트 v1: JGB37 ×4, MDD10A ×2, XL430 ×4 |

### 핀 배정 (v2)

| 부품 | 단자 | OpenCR |
|---|---|---|
| MDD10A #1 (앞 FL/FR) | PWM1 / PWM2 · DIR1 / DIR2 · GND | D5 / D6 · J3 50 / 51 · JP1 GND |
| MDD10A #2 (뒤 RL/RR) | PWM1 / PWM2 · DIR1 / DIR2 · GND | D9 / D10 · J3 52 / 53 · J3 GND |
| 엔코더 A FL / FR / RL / RR | 노랑 | D2 / D4 / D7 / D8 |
| 엔코더 B FL / FR / RL / RR | 초록 | J3 54 / 55 / 56 / 57 |
| XL430 ID1→ID2 / ID3→ID4 | TTL | J15 / J16 |
| Raspberry Pi 5 | USB | OpenCR micro-USB (시리얼) |

### 전원

- 3S LiPo 11.1V → 퓨즈 10A → 메인 스위치 → MDD10A ×2 (B+/B−), OpenCR J14 (XL430 전원 포함)
- Raspberry Pi 5는 모터 배터리와 분리
  - 1단계: 차체 밖에 두고 USB-C 5V 5A 어댑터로 전원 공급, 웹캠·라이다·OpenCR은 USB 테더로 연결, 노트북과는 LAN SSH
  - 2단계: 전용 배터리 홀더 팩 → 5V 6A급 강압 컨버터 → USB-C (`config.txt`에 `usb_max_current_enable=1`)

## 구조 한눈에

| 폴더 | 누가 | 내용 |
|---|---|---|
| `software/` | 라즈베리파이 | 자율주행 `remo_nav` (웹캠 + 2D 라이다 인식 → 우회·턱 넘기 판단 → OpenCR 명령) + 웹 UI + 캘리브레이션 도구 |
| `ReMO_UI/` | 라즈베리파이 | 자율주행 없이 수동 조종·자세 제어만 하는 폰 UI (가벼운 버전) |
| `firmware/remo_drive_ecc7/` | OpenCR | **지금 올려 쓰는 펌웨어** (`ecc7+pi2`: 구동·편심·IMU·수평 유지 + 파이 통신 + 설정 자동 저장) |
| `docs/opencr_protocol.md` | 펌웨어 담당 | 파이 ↔ OpenCR 통신 규약 — **펌웨어 고치기 전에 꼭 읽기** |

판단은 파이가, 모터 구동·편심·IMU·안전(0.5초 워치독)은 OpenCR이 맡습니다.

## 자율주행 (Raspberry Pi 5)

`software/` — 웹캠 + 2D 라이다만 사용. 라이다에 걸리는(스캔면보다 높은) 장애물은 우회하고, 웹캠에만 보이는 낮은 턱은 넘습니다. 하드웨어 없이 돌려 보는 시뮬레이션 포함. 자세한 내용은 [software/README.md](software/README.md).

```bash
cd software
python3 tools/calibrate.py        # 라이다·웹캠 캘리브레이션 (처음 한 번)
python3 -m remo_nav --web         # 자율주행 + 웹 UI → http://<파이 주소>:8000
python3 -m pytest -q tests        # 하드웨어 없이 테스트
```

> `software/config.yaml`의 라이다·웹캠 값은 로봇마다 다릅니다. 실제 로봇의 캘리브레이션 값은 파이의 `config.yaml`에 있습니다.

## 펌웨어

| 경로 | 내용 |
|---|---|
| `firmware/remo_drive_ecc7/` | **메인 펌웨어 (ecc7+pi2).** 구동·편심·IMU·수평 유지 + 파이 통신(`lr`/`hb`/`st`/`id`, 워치독) + `z`/`cal`/`lz` 결과 OpenCR에 자동 저장(`ee`로 확인). 통신 규약은 [docs/opencr_protocol.md](docs/opencr_protocol.md) |
| `firmware/motor1_test/` | 모터 1개 단품 테스트 (OpenCR + MDD10A + JGB37 엔코더) |

> 처음 올린 뒤 한 번: 평지에서 `lz` → `cal` (웹 UI의 'IMU 0점' → 'IMU 축 맞추기'). 저장되니 다음부터는 안 해도 됨.

> `motor1_test.ino`는 단품 테스트용 배선(DIR → D6, 엔코더 B → D3)을 씁니다. v2 전체 배선(DIR1 → J3 50, 엔코더 B → J3 54)과 다르니, 차체에 조립한 상태로 돌릴 때는 코드 상단 핀 번호를 바꾸세요.
