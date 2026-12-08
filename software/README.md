# ReMO 자율주행 v0.2 (Raspberry Pi 5)

넘을 수 있는 턱(≤ 50mm)은 편심 모드로 넘고, 못 넘는 장애물은 돌아간다.
센서 입력부터 OpenCR 주행 명령까지 한 번에 이어지는 파이프라인이고, 판단은 규칙 기반이다 (학습 모델 없음).

## 2026-12-08 지금 구성: 웹캠 + 2D 라이다 + 펌웨어 remo_drive_ecc7 (ecc7+pi2)

- **센서는 웹캠 + 2D 라이다 두 개만.** `config.yaml`에서 ToF·초음파 꺼짐. 라이다 스캔면 높이가 곧 '넘을 수 있는 한계'
  (라이다에 잡힘 = 못 넘음 → 우회 / 웹캠에만 잡힘 = 낮은 턱). 그래서 `lidar.height_mm`를 실제 장착 높이로 재서 넣어야 함
- **OpenCR 연결은 `ecc5_link.py`** (`opencr.protocol: ecc5`). 아래 `$CMD/$STA`는 예전 설계라 펌웨어에 없음.
  속은 ReMO_UI와 같은 `remo_link.py` (`lr 왼 오` / `st` / 워치독 0.5초). v(mm/s)·w(rad/s) → 좌우 PWM은 `opencr.drive` 보정값으로 근사
- **턱 넘기는 꺼둠** (`decision.climb_enabled: false`) = 보이는 장애물은 전부 우회. 펌웨어에 편심 턱 넘기 순서가 생기면
  `ecc5_link.py`의 턱 넘기 부분(지금은 `climb.drive_s`초 저속 주행만)을 바꾸고 켜면 됨
- 펌웨어 처음 올린 뒤 한 번: 평지에서 UI 'IMU 0점' → 'IMU 축 맞추기'(`cal`, 약 13초). OpenCR에 저장돼서 다음부터는 안 해도 됨 ('저장값 보기'로 확인)
- yaw(방향)는 펌웨어 ecc5+pi2부터 `st` 끝에 옴. ecc5+pi면 명령 회전으로 추정 (부정확)
- 라이다 바닥 찍힘 필터: 차체가 기울면(피치·롤) 스캔면이 바닥에 닿는 점을 버림 (`lidar.floor_filter`)
- ReMO_UI(수동 조종)와 remo_nav는 둘 다 OpenCR 포트를 쓰므로 **한 번에 하나만** 실행

아래는 원래 설계(v0.2) 설명.

```
라이다 · ToF · 웹캠 · (OpenCR 경유) 초음파·IMU
        │
  perception.py   높이 게이트 + 단기 기억 → 정면이 clear / low / tall
        │
  planner.py      CRUISE · LOW_APPROACH · CLIMB · ESCAPE · STOP
        │
  mission.py      대기 · 자율주행 · 수동 · 복귀 · 비상정지 + 오류 복구   ←→  server.py  노트북 브라우저 UI (Wi-Fi)
        │
  opencr_link.py  $CMD,v,w,mode  →  OpenCR (100Hz 자세 제어 · 편심 시퀀스 · 고장 감시)
```

## 핵심 아이디어 — 높이 게이트

2D 라이다는 한 높이의 평면만 보므로 장애물 높이를 모른다. 그래서 센서를 높이별로 배치하고,
같은 장애물이 어느 센서에 잡히는지로 높이를 가른다.

| 센서 | 장착 | 보이는 것 | 역할 |
|---|---|---|---|
| 2D 라이다 (D500) | 차체 위, 지면 150mm | 150mm 넘는 것 | 키 큰 장애물 · 우회 방향 선택 |
| ToF | 앞 범퍼, **지면 50mm, 수평** | 50mm(넘을 수 있는 한계) 넘는 것 | "넘을 수 없음" 판정 |
| USB 웹캠 | 180mm, 30° 아래로 | 바닥이 아닌 모든 것 (높이 모름) | 낮은 턱까지 위치 · 폭 |
| 초음파 ×3 (OpenCR) | 범퍼 40mm | 40mm 넘는 것 | 보조 근접 감지 |

- 정면 중앙에 뭔가 있는데(카메라·초음파) ToF·라이다엔 안 잡힘 → **낮은 턱 → CLIMB**
- ToF나 라이다에 잡힘 → **넘을 수 없음 → 우회**
- ToF가 못 보는 통로 가장자리에만 있는 것 → 높이를 모르니 넘을 수 없다고 보고 우회 (보수적으로)

`climb_limit_mm: 50`은 편심량 e = 30mm의 이론 최대치 2e = 60mm에서 안전 여유를 뺀 값이다.
ToF 장착 높이(`tof.height_mm`)를 이 값과 같게 맞추는 것이 핵심이다.

**단기 기억:** ToF는 정면 한 줄만 보고, 카메라는 범퍼 앞 150mm 안이 사각지대다.
그래서 한 번 본 장애물은 이동 거리 추정으로 몇 초 동안 기억한다.
ToF가 잡은 점 근처의 카메라 점은 "넘을 수 없음"으로 승격해서 장애물 폭 전체를 기억한다.

## 노트북 관제 UI (`--web`)

Pi가 웹페이지를 띄우고, 같은 Wi-Fi의 노트북 브라우저로 접속한다. 노트북에는 설치할 것이 없다.

```bash
./run_robot.sh --web                # Pi: 실제 로봇. 시작은 UI의 '자율주행 시작' 버튼
./run_robot.sh --web --dry-run      # Pi: OpenCR 없이 센서·판단만 (모터 안 움직임)
py -m remo_nav --sim course --web   # Windows 노트북: 하드웨어 없이 시뮬레이션 + 같은 UI
```

실행하면 터미널에 접속 주소가 나온다 (`http://remo.local:8000` 또는 `http://<Pi IP>:8000`).

| 화면 | 내용 |
|---|---|
| 3D 화면 | ReMO 모델이 추정 위치·IMU 롤/피치/요대로 움직임. 지나온 길, 출발점, 라이다 점(네이비), 웹캠이 본 장애물(주황), ToF(빨강). 시점: 자유 / 뒤에서 / 위에서 |
| 웹캠 | 실시간 영상. 바닥이 아니라고 본 부분을 빨갛게 칠함 (`camera.floor_thresh` 튜닝용) |
| 상태 | 속도·회전, 출발점까지 거리, 정면 장애물 거리, 롤·피치, 센서 4개 연결 상태, 바퀴 4개 고장 여부 |
| 명령 | 자율주행 시작 · 정지(`Space`) · 출발점 복귀 · 여기를 출발점으로 · 비상 정지(`Esc`)/해제 · 수동 조종(`WASD`/방향키) |
| 이벤트 | 모드 전환·센서 끊김·복구 동작 기록 |

**출발점 복귀:** '자율주행 시작'을 누른 위치가 출발점이다 ('여기를 출발점으로'로 다시 지정 가능).
'출발점 복귀'를 누르면 출발점 방향을 목표로 같은 판단(우회·턱 넘기)을 써서 돌아오고, 200mm 안에 들어오면 멈춘다.

**오류 복구** (값은 `config.yaml`의 `comm` · `recovery` · `sensors`)

| 상황 | 대응 |
|---|---|
| 노트북 통신 끊김 | 1.5초 → 정지(수동) / 일시 정지(자율주행). 다시 연결되면 자동 재개. 10초 넘게 끊기면 출발점으로 자동 복귀 |
| 끼임 (명령만큼 안 움직임) | 직진: 정면 장애물까지 라이다 거리가 안 줄어듦 / 회전: IMU yaw가 안 바뀜 → 후진(뒤가 비었을 때) → 빈 쪽으로 70° 회전 → 재시도 |
| 막힘 (갈 곳 없음) | 8초 동안 빈 방향을 못 찾으면 같은 복구 동작. 60초 안에 3번 넘게 실패하면 정지하고 수동 조종 요청 |
| 센서 끊김 | 각 드라이버가 자동 재연결 (USB를 다시 꽂으면 복구). 라이다 → 감속, ToF → 높이 확인 불가라 턱 넘기 금지, 라이다·웹캠 둘 다 → 일시 정지, OpenCR → 정지 |
| 바퀴 고장 | 1개: 80mm/s 제한 · 턱 넘기 금지 / 2개 이상: 주행 중지 |
| 비상 정지 | `Esc` 또는 버튼. '해제'를 누르기 전까지 어떤 명령도 안 받음 |

**3D 모델:** `remo_nav/web/model/remo.json`(+ `remo.bin`)이 있으면 그 모델을, 없으면 부품 리스트 치수로 만든 임시 모델을 띄운다.
CATIA 모델을 넣는 방법: STEP(.stp)을 그대로 변환한다 (`tools/step_mesh.py`, 외부 CAD 프로그램 없음, 약 4초).
지금 들어 있는 모델은 `remo.stp`(CATIA V5, 부품 58개)를 변환한 것이다. 이 모델은 위가 +y, 정면이 +z다.

```bash
python tools/model_convert.py remo.stp --forward z --up y      # 앞뒤가 뒤집혀 보이면 --forward -z
```

GLB · STL도 받는다 (`python tools/model_convert.py remo.glb --forward x --up z`).

화면 디자인은 WE'R EV 디자인 토큰(웜 그레이 배경, 흰 카드, 네이비 포인트)을 노트북 관제 화면에 맞게 다시 구성했다.
3D는 three.js r170 (MIT, `remo_nav/web/vendor/`)을 같이 넣어 두어 인터넷 없이 동작한다.

시뮬레이션 모드(`--sim … --web`)에는 **고장 주입** 칸이 있어 위 상황을 하드웨어 없이 재현할 수 있다.

> 보안: 비밀번호가 없어 같은 Wi-Fi의 누구나 접속·조종할 수 있다. 시연은 휴대폰 핫스팟 같은 전용망에서 한다.

## 시뮬레이션 (노트북에서 하드웨어 없이)

```bash
cd software
pip install -r requirements.txt
python3 -m remo_nav --sim course --live                # 시연용 애니메이션 창
python3 -m remo_nav --sim course --video demo.mp4      # 시연용 동영상 저장
python3 -m remo_nav --sim course --plot course.png     # 경로 그림 + 진행 기록(개발용)
python3 -m pytest -q tests
```

시나리오: `tall_box` · `low_step` · `mid_box` · `course`. 만들어 둔 시연 영상: `docs/demo_course.mp4`, `docs/demo_mid_box.mp4`

| 시나리오 | 결과 |
|---|---|
| `tall_box` 300mm 상자 | 라이다로 보고 우회 |
| `low_step` 통로 전체를 막은 40mm 턱 | 턱 넘기 1회 |
| `mid_box` 80mm 상자 (라이다엔 안 보임) | ToF로 보고 우회 |
| `course` 35mm 턱 → 400mm 상자 → 90mm 상자 | 넘기 1 + 우회 |

![course](docs/sim_course.png)

## 센서만 시험 (OpenCR 없이 · 드라이런)

OpenCR 펌웨어가 없어도 라이다·웹캠을 꽂고 인식과 판단을 확인할 수 있다. 모터 명령은 보내지 않고 화면에만 표시한다.

```bash
# Windows 노트북에 라이다·웹캠 직접 연결 (ToF는 Pi I2C 전용이라 끈다)
py -m remo_nav --dry-run --view --set lidar.port=COM5 --set tof.enabled=false --set camera.device=0

# Pi 5 데스크톱(모니터·VNC)에서
./run_robot.sh --dry-run --view
# Pi에 SSH만 연결했을 때 (창 없이 터미널 출력만)
./run_robot.sh --dry-run
```

- `--dry-run`: 가짜 OpenCR(항상 정상·수평). 로봇이 안 움직이므로 단기 기억도 이동시키지 않는다
- `--view`: 왼쪽은 위에서 본 라이다·카메라·ToF 점과 현재 판단, 오른쪽은 웹캠 화면(빨강 = 바닥이 아님). 창을 닫으면 종료
- `--set KEY=VALUE`: `config.yaml` 값을 그때만 덮어쓰기 (여러 번 가능)

## 로봇에서 실행 (Pi 5)

1. 배선: `docs/wiring/ReMO_wiring_v2.png`. ToF는 Pi I2C에 연결한다: 1번 3.3V, 3번 SDA, 5번 SCL, 6번 GND
2. I2C 켜기 (Raspberry Pi OS: `sudo raspi-config` → Interface → I2C), `i2cdetect -y 1`로 ToF 주소(0x29) 확인
3. 장치 이름 확인: 라이다 `/dev/ttyUSB0`, OpenCR `/dev/ttyACM0`, 웹캠 `/dev/video0` → 다르면 `config.yaml` 수정
4. `config.yaml`의 `TODO 실측`(차체 폭·길이)과 센서 장착 위치·높이를 실제 값으로 바꾸기
5. 바퀴를 띄운 상태로 먼저 실행해 상태 출력 확인 → 바닥에서 실행

```bash
pip install -r requirements.txt --break-system-packages
./run_robot.sh                 # Ctrl+C 정지, 주행 로그는 logs/run_*.csv
```

ROS2 없이 순수 Python으로 돈다. 나중에 SLAM · 경로계획이 필요하면 ROS2(Jazzy)로 옮긴다.

## OpenCR 쪽에서 구현할 것 (프로토콜)

ASCII 한 줄, 115200 baud. `XX`는 `$`와 `*` 사이 문자의 XOR (16진수 2자리).

```
Pi → OpenCR (15Hz)   $CMD,<v mm/s>,<w mrad/s>,<mode>*XX
                     mode 0 = 일반 주행, 1 = 턱 넘기 요청, 2 = 정지
OpenCR → Pi (20Hz)   $STA,<mode>,<fault_mask>,<roll cdeg>,<pitch cdeg>,<yaw cdeg>,<us_l>,<us_c>,<us_r>*XX
                     mode = 실제 수행 중 모드 (턱 넘기 시퀀스가 끝나면 0으로 복귀)
                     fault_mask bit0~3 = FL, FR, RL, RR 바퀴 고장 / 초음파 mm, 실패 0
```

- `$STA` 끝에 선택 항목 `,<odo_mm>`(엔코더 누적 이동 거리, 네 바퀴 평균, 후진 −)를 붙이면 위치 추정에 엔코더를 쓴다 → 출발점 복귀가 정확해진다
- `v`, `w` → 스키드 조향: 왼쪽 = v − w·B/2, 오른쪽 = v + w·B/2 (B = 좌우 바퀴 간격)
- mode 1을 받으면 OpenCR가 편심 턱 넘기 시퀀스(접촉 감지 → 앞바퀴 들기 → 전진 → 뒷바퀴)를 수행하고, 끝나면 `$STA`의 mode를 0으로 돌린다
- **워치독:** 0.5초 동안 `$CMD`가 안 오면 스스로 정지
- 바퀴 고장(fault_mask ≠ 0)이면 Pi는 속도를 80mm/s로 제한하고 턱 넘기를 시도하지 않는다

## 파일

| 파일 | 내용 |
|---|---|
| `config.yaml` | 모든 파라미터 (치수 · 속도 · 거리 임계값 · 센서 장착 위치) |
| `remo_nav/lidar_ld19.py` | D500(LD19) 패킷 파서 (CRC8 검증) |
| `remo_nav/tof.py` | VL53L0X / VL53L1X |
| `remo_nav/vision.py` | 웹캠 바닥 색 분할 → 띠별 장애물 거리 |
| `remo_nav/opencr_link.py` | OpenCR 시리얼 프로토콜 |
| `remo_nav/perception.py` | 높이 게이트 · 단기 기억 · 정면 판정 |
| `remo_nav/planner.py` | 상태 기계 · 반응형 방향 선택 |
| `remo_nav/mission.py` | 모드 전환 · 출발점 복귀 · 오류 복구 (끼임·막힘·센서·통신·바퀴) |
| `remo_nav/server.py` | 웹 서버 (표준 라이브러리만): 상태 스트림 · 명령 · 웹캠 영상 |
| `remo_nav/web/` | 브라우저 관제 화면 (`index.html`, `app.js`, `scene3d.js`, `vendor/` three.js, `model/` 3D 모델) |
| `tools/model_convert.py` | STEP · GLB · STL → 3D 모델 파일 (`tools/step_mesh.py`: STEP 읽기·삼각분할) |
| `remo_nav/live_view.py` | `--view` matplotlib 창 (로봇에 모니터를 연결했을 때) |
| `remo_nav/sim.py` | 2D 시뮬레이터 (높이 있는 장애물, OpenCR 흉내, 고장 주입) |

## 한계 (v0.2)

- 자율주행 목표는 "출발 방향 유지"다. 우회한 뒤 원래 직선으로 복귀하지는 않는다 (출발점 복귀는 됨)
- 위치 추정은 명령 속도 + IMU yaw 적분이다. 끼이거나 미끄러지면 지도 위 위치가 실제보다 앞서 나가고 복귀 지점도 그만큼 틀린다. OpenCR가 `$STA`에 엔코더 거리를 붙이면 정확해진다
- 끼임 감지(직진)는 정면 2.5m 안에 라이다로 보이는 물체가 있어야 한다. 빈 복도에서는 회전 끼임만 잡힌다
- 카메라 바닥 분할은 단색 바닥 · 고른 조명을 가정한다. 무늬 있는 바닥에서는 `floor_thresh` 튜닝이 필요하다
- 낮은 턱 옆에 붙은 50~150mm 장애물은 ToF 빔 밖이면 높이를 놓칠 수 있다
