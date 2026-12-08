# 파이 ↔ OpenCR 통신 규약 (펌웨어 담당 필독)

자율주행은 **라즈베리파이(`software/remo_nav`)가 판단**하고, **OpenCR(`firmware/remo_drive_ecc7`)은 받은 명령대로 모터를 돌립니다.**
펌웨어를 고칠 때 아래 약속만 지키면 파이 코드는 손댈 필요가 없습니다.

- 연결: USB 시리얼, 115200 baud, 줄 끝 `\n`
- 현재 버전: `ecc7+pi2` (파일 위쪽 `FW_VERSION`). 파이는 버전 글자를 따지지 않음 — 바꿔도 됨

## 꼭 남겨야 하는 명령 5개

| 명령 | 파이가 보내는 빈도 | OpenCR 동작 | 응답 |
|---|---|---|---|
| `lr L R` | 초당 10번 | 왼쪽/오른쪽 구동 PWM (-255~255). `m`과 같지만 **출력 없이** | 없음 |
| `hb` | 필요할 때 | 하트비트. `hb`나 `lr`을 한 번 받으면 워치독 켜짐 | 없음 |
| `st` | 초당 5~10번 | 상태 한 줄 (아래 형식) | `ST,...` |
| `id` | 연결할 때 | 버전 확인 | `ID,ReMO,ecc7+pi2` |
| `host off` | 수동 디버깅 때 | 워치독 끄기 | 확인 메시지 |

### `st` 응답 형식 (20칸, 쉼표 구분, 순서 고정)

```
ST,ms,curL,curR,tgtL,tgtR,pitch,roll,cmdPitch,cmdRoll,lv,FL,FR,RL,RR,safe,online,err,host,yaw
```

| 칸 | 뜻 |
|---|---|
| `ms` | `millis()` |
| `curL,curR` / `tgtL,tgtR` | 지금 PWM / 목표 PWM |
| `pitch,roll` | IMU 기울기 (deg) |
| `cmdPitch,cmdRoll` | 자세 명령값 (deg) |
| `lv` | 수평 유지 켜짐 1/0 |
| `FL,FR,RL,RR` | 편심 모터 각도 (deg), 못 읽으면 `nan` |
| `safe,online,err` | 편심 모터 4개 비트 마스크 (FL=1, FR=2, RL=4, RR=8) |
| `host` | 워치독 켜짐 1/0 |
| `yaw` | IMU yaw (deg). 파이가 방향 유지에 씀 |

칸을 **추가하려면 맨 뒤에만** 붙여 주세요. 중간에 끼우거나 순서를 바꾸면 파이가 잘못 읽습니다 (그때는 파이 `remo_link.py`의 `Status.parse`도 같이 고쳐야 함).

## 워치독 (안전 장치)

`hb`나 `lr`을 받은 뒤 **0.5초 동안 아무것도 안 오면 구동 모터를 0으로** 합니다.
파이 프로그램이 죽거나 USB가 빠져도 로봇이 혼자 달려가지 않게 하는 장치라 **지우면 안 됩니다.**

## 주의: 시리얼 처리를 막지 마세요

- `loop()`가 오래 멈추면(긴 `delay()`, `readStringUntil`, 몇 초 걸리는 동작) 그동안 `lr`을 못 읽어 워치독이 걸리고 파이 연결이 끊겼다 다시 붙습니다.
- 지금 코드는 `handleSerial()`이 **안 막히는 줄 읽기**를 씁니다. 이 구조는 유지해 주세요.
- `cal`, `u go`, `r`처럼 원래 몇 초 걸리는 명령은 자율주행 중에 보내지 않으므로 괜찮습니다.

## 웹 UI가 보내는 펌웨어 명령

| UI 버튼 | 보내는 줄 |
|---|---|
| 자세 슬라이더 / 기준 자세 | `t 피치 롤` |
| 수평 유지 ON/OFF | `lv on` / `lv off` |
| 높이 auto / 고정 | `h auto` / `h mm` |
| 토크 ON/OFF · 재부팅 | `on` / `off` · `r` |
| 편심 보내기 | `e 각도` / `eN 각도` |
| IMU 0점 · IMU 축 맞추기 · 저장값 보기 | `lz` · `cal` · `ee` |

`cal`은 약 13초 동안 시리얼을 못 읽어서 파이 연결이 잠깐 끊겼다 다시 붙습니다 (정상). 주행 중에는 UI가 막습니다.

## 팀원 명령은 그대로

`f`/`b`/`s`, `a`/`d`/`aa`/`dd`, `m`, `v`, `e`, `t`, `h`, `lv`, `on`/`off`, `r`, `u`, `z`, `lz`, `cal`, `ee`, `imu`, `i`, `p` 는 전부 원래대로 동작합니다.
파이 UI의 자세·편심 버튼은 위 표의 명령을 그대로 보냅니다. **이름이나 인자 형식을 바꾸면** `software/remo_nav/server.py`의 `_ocr()`도 같이 바꿔야 하니 알려 주세요.

## 펌웨어를 새로 고쳤을 때 옮겨야 할 부분

새 버전을 처음부터 만들었다면 `remo_drive_ecc7.ino`에서 아래만 옮기면 됩니다.

1. 파일 맨 위 `[파이 통신]` 주석과 전역 변수 (`FW_VERSION`, `WD_MS`, `hostMode`, `lastHostMs`)
2. `printStatus()`, `handleLRQuiet()`
3. `handleLine()` 앞부분 (`hb` / `lr` / `st` / `id` / `host off` 처리)
4. `handleSerial()` (안 막히는 줄 읽기)
5. `loop()` 안의 워치독 몇 줄

## 확인 방법 (파이에서)

```bash
python3 -c "import serial,time; s=serial.Serial('/dev/ttyACM0',115200,timeout=1); time.sleep(2); s.reset_input_buffer(); s.write(b'id\nst\n'); time.sleep(0.5); print(s.read(500).decode(errors='ignore'))"
```

`ID,ReMO,...` 와 20칸짜리 `ST,...` 가 나오면 정상입니다.
