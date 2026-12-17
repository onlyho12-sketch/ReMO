# ReMO_UI — 폰으로 조종 (라즈베리파이 5 ↔ OpenCR)

```
폰 브라우저 ──(와이파이/핫스팟, HTTP)──> 라즈베리파이 5  server.py ──(USB 시리얼 115200)──> OpenCR  remo_drive_ecc7
                                                remo_link.py                                    구동 4 + 편심 XL430 4
```

`remo_nav`(자율주행 v0.2)에서 **화면 디자인·3D 모델·웹 서버 구조만** 가져와, 지금 펌웨어(ecc4 텍스트 명령)로 바로 도는 수동 조종 화면으로 만든 것.
설치할 것은 `pyserial` 하나 (서버는 파이썬 표준 라이브러리).

## 1. OpenCR 펌웨어 (ecc7+pi2)

`../firmware/remo_drive_ecc7/remo_drive_ecc7.ino` (저장소 최상위 firmware 폴더) = **팀원 ecc7 (2026-12-08): ecc5 + 파이 통신 + 설정 자동 저장 + 자율주행 중 수평 유지 수정**. 팀원 코드의 명령(`f`/`b`/`s`, `a`/`d`/`aa`/`dd`, `m`, `v`, `e`, `t`, `h`, `lv`, `on`/`off`, `r`, `u`, `z`, `lz`, `cal`, `imu`, `i`, `p`)은 **하나도 안 바뀌었고** 아래만 추가됨.

| 명령 | 뜻 |
|---|---|
| `lr 왼 오` | 좌/우 PWM (-255~255). `m`과 같지만 출력 없음 (파이가 초당 10번 보냄) |
| `hb` | 하트비트. `hb`/`lr`을 한 번 받으면 **워치독** 켜짐: 0.5초 조용하면 구동 정지 |
| `st` | 상태 한 줄 `ST,ms,curL,curR,tgtL,tgtR,pitch,roll,cmdPitch,cmdRoll,lv,FL,FR,RL,RR,safe,online,err,host,yaw` (yaw는 pi2부터, 자율주행 방향 유지용) |
| `id` | `ID,ReMO,ecc7+pi2` (파이가 연결 확인용) |
| `host off` | 워치독 끄기 (시리얼 모니터로 다시 손으로 쓸 때) |

팀원 코드에서 바뀐 줄은 시리얼 읽는 부분뿐 (`readStringUntil` → 안 막히는 줄 읽기, 줄이 덜 오면 1초 멈추던 문제 제거).
시리얼 모니터로 손으로 쓸 때는 예전과 똑같음 (`hb`를 안 보내니 워치독도 안 걸림).

> `v`는 팀원 코드에서 이미 '속도 회전'(아케이드)이라 파이용 좌우 명령은 `lr`로 이름을 따로 씀.
> `cal`, `u go`, `r`처럼 몇 초 걸리는 명령 중에는 OpenCR이 시리얼을 못 읽어서 파이 연결이 한 번 끊겼다 다시 붙을 수 있음 (정상).
> 팀원이 펌웨어를 더 고치면, 파일 맨 위 `[파이 통신]` 주석과 `printStatus` / `handleLRQuiet` / `handleLine` 앞부분 / `handleSerial` / `loop()` 워치독만 옮기면 됨.

## 2. 파이 설치 (한 번만)

Windows PowerShell 에서 폴더 통째로 복사:

```powershell
scp -r ReMO_UI <파이계정>@<파이IP>:~/
```

파이(SSH)에서:

```bash
sudo apt install -y python3-serial          # pip 대신 apt (Bookworm 은 pip 막혀 있음)
sudo cp ~/ReMO_UI/setup/99-opencr.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/opencr                           # OpenCR 꽂으면 생김
```

## 3. 실행

```bash
cd ~/ReMO_UI
python3 remo_cli.py        # ① 먼저 SSH 콘솔로 통신 확인: st / teleop / e 15 / t 5 0 ...
./run_ui.sh                # ② 폰 UI: 터미널에 나온 http://<파이IP>:8000 을 폰으로 열기
```

노트북에서 하드웨어 없이 UI만 보기 (Windows 도 됨): `py server.py --sim` → `http://localhost:8000`

**폰 화면** (모니터는 remo_nav 관제 화면과 같은 3열 배치, 820px 이하에서 폰 배치로 바뀜)

| 카드 | 내용 |
|---|---|
| 상태 | 대기 / 주행 중 / 수평 유지 중 / 비상 정지 / 연결 안 됨 + 편심 잠금·에러 경고 |
| 3D | CAD 모델이 IMU 측정 피치·롤대로 기울어짐. 시점: 자유 / 옆(피치) / 앞(롤) |
| 주행 | ▲◀▼▶ 누르는 동안만 이동, 최대 속도 슬라이더. 노트북은 WASD·방향키, Space 정지, Esc 비상정지 |
| 자세 | 피치·롤 슬라이더(떼면 `t` 전송), 기준 자세, 수평 유지 ON/OFF, 차체 높이 auto/고정 |
| 편심모터 | 토크 ON/OFF, 재부팅, 개별 각도(`e`/`e2`), IMU 0점 |
| 개발자 | OpenCR 명령 그대로 (`i`, `p`, `u` 등). 구동 명령(f/b/s/a/d/m/v/lr/숫자)은 막힘, `z`는 확인 후 |
| 아래 고정 (폰) | 정지 · 비상 정지 |

## 4. 안전장치

| 상황 | 동작 |
|---|---|
| 폰 와이파이 끊김 / 버튼 뗌 | 0.5초 안에 파이가 구동 0 |
| 파이 프로그램 죽음 / USB 빠짐 | OpenCR 워치독 0.5초 → 구동 정지. 파이는 1초마다 재연결, 다시 붙으면 속도 0부터 |
| 비상 정지 | 구동 0 + 수평 유지 끔, 해제 전까지 주행 거부. **편심은 지금 자세 유지** (토크를 끄면 차체가 주저앉으니까) |
| 편심 | 팀원 ecc5 안전장치 그대로 (허용 창 −20~170°, 배경 감시, 위치 못 읽으면 토크 안 켬) |

비밀번호가 없어서 같은 와이파이의 누구나 조종 가능 → 시연은 폰 핫스팟 같은 전용망에서.

## 5. 부팅하면 자동 실행 (선택)

```bash
mkdir -p ~/.config/systemd/user && cp ~/ReMO_UI/setup/remo-ui.service ~/.config/systemd/user/
systemctl --user daemon-reload && systemctl --user enable --now remo-ui
sudo loginctl enable-linger $USER          # 로그인 안 해도 실행
journalctl --user -u remo-ui -f            # 로그 보기
```

## 6. 테스트 (하드웨어 없이, 파이/리눅스)

```bash
python3 tests/test_link.py     # 가짜 OpenCR(pty)로 연결·하트비트·상태·워치독·재연결 확인
```

## 파일

| 파일 | 내용 |
|---|---|
| `remo_link.py` | 파이 ↔ OpenCR 시리얼 링크 (자동 포트 탐색, 재연결, 하트비트, `ST` 파싱). 나중에 자율주행 코드도 이걸 쓰면 됨 |
| `server.py` | 웹 서버 (`/api/stream` 상태, `/api/cmd` 명령) |
| `sim_link.py` | 가짜 OpenCR (`--sim`) |
| `remo_cli.py` | SSH 콘솔 + 키보드 조종(`teleop`) |
| `web/` | 화면 (`index.html`, `app.js`, `scene3d.js`) + three.js r170 (`vendor/`, MIT) + CAD 모델 (`model/`) |
| `../firmware/remo_drive_ecc7/` | OpenCR 펌웨어 (저장소 최상위) |
| `setup/` | udev 규칙, 자동 실행 서비스 |

## 아직 안 한 것

- IMU 축·부호: 펌웨어 주석대로 '추정'. `imu` 명령으로 확인 후 펌웨어의 `IMU_*_AXIS/SIGN` 수정
- `remo_nav`(자율주행)는 `$CMD/$STA` 프로토콜을 기다리는데 펌웨어에 아직 없음 → 나중에 `remo_nav`가 `remo_link.py`를 쓰게 바꾸는 게 빠름
- 웹캠 영상·라이다 표시는 뺐음 (자율주행 붙일 때 remo_nav 쪽에서)
