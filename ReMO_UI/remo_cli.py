#!/usr/bin/env python3
"""
ReMO 파이 <-> OpenCR 테스트 콘솔  (SSH 로 접속해서 바로 쓰는 용도)

    python3 remo_cli.py              # 포트 자동 탐색
    python3 remo_cli.py /dev/ttyACM0 # 포트 직접 지정

명령 (나머지는 OpenCR 에 그대로 전달: e 30 / t 5 0 / lv on / on / off / i / r / p ...)
    teleop      키보드 조종 (w/x 전후, a/d 회전, s/스페이스 정지, q 나가기)
    구동은 OpenCR 시리얼 모니터와 같은 명령 (파이가 lr 로 바꿔서 계속 보냄):
    f / b / s   전진 / 후진 / 정지 (100)
    a / d       피벗 좌/우회전      aa / dd   제자리 좌/우회전 (120)
    m 왼 오     좌우 따로 PWM      v 속도 회전   (회전 + = 좌회전)
    숫자        양쪽 같은 PWM  (예: 120, -60)
    st          최신 상태 보기
    watch       상태 1초마다 출력 켜기/끄기
    help / quit
"""

import logging
import sys
import threading
import time

from remo_link import RemoLink, Status

DRIVE = 100
TURN = 120
TURN_CMDS = {"a": (0, TURN), "d": (TURN, 0), "aa": (-TURN, TURN), "dd": (TURN, -TURN)}
NAMES = ["FL", "FR", "RL", "RR"]

_quiet = threading.Event()        # teleop 화면 중엔 OpenCR 메시지 출력 안 함
_recent: list = []                # teleop 화면 아래에 보여줄 최근 메시지


def fmt_status(st: Status, age: float) -> str:
    def d(v):
        return " -- " if v is None else f"{v:6.1f}"
    ecc = []
    for i in range(4):
        tag = "" if st.ecc_safe[i] else (" 잠금" if st.ecc_online[i] else " 응답X")
        if st.ecc_error[i]:
            tag += " 에러!"
        ecc.append(f"{NAMES[i]} {d(st.ecc_deg[i])}°{tag}")
    return (
        f"구동 L/R  현재 {st.cur_l:4d}/{st.cur_r:4d}  목표 {st.tgt_l:4d}/{st.tgt_r:4d}"
        f"   워치독 {'ON' if st.host_mode else 'off'}\n"
        f"IMU pitch {d(st.pitch)}  roll {d(st.roll)}   "
        f"명령 pitch {st.cmd_pitch:5.1f} roll {st.cmd_roll:5.1f}   수평유지 {'ON' if st.level_on else 'off'}\n"
        f"편심  " + " | ".join(ecc) + f"\n(상태 {age*1000:.0f}ms 전)"
    )


def print_status(link: RemoLink) -> None:
    st, age = link.status, link.status_age()
    if st is None:
        print("아직 상태 없음 (연결 확인)")
    else:
        print(fmt_status(st, age))


def on_line(line: str) -> None:
    _recent.append(line)
    del _recent[:-5]
    if not _quiet.is_set():
        print(f"  [OpenCR] {line}")


def on_conn(ok: bool, msg: str) -> None:
    if not _quiet.is_set():
        print(f"  *** {msg}")


def teleop(link: RemoLink) -> None:
    import curses

    def ui(scr):
        curses.curs_set(0)
        scr.nodelay(True)
        speed = turn = 0
        STEP, TSTEP = 20, 20
        while True:
            k = scr.getch()
            if k == ord("w"):
                speed += STEP
            elif k == ord("x"):
                speed -= STEP
            elif k == ord("a"):
                turn += TSTEP
            elif k == ord("d"):
                turn -= TSTEP
            elif k in (ord("s"), ord(" ")):
                speed = turn = 0
            elif k in (ord("q"), 27):
                break
            speed = max(-255, min(255, speed))
            turn = max(-255, min(255, turn))
            link.drive(speed, turn)

            scr.erase()
            scr.addstr(0, 0, "ReMO teleop   w/x 전후  a/d 회전  s/스페이스 정지  q 나가기")
            scr.addstr(1, 0, f"연결: {'OK ' + str(link.port_in_use) if link.connected else '끊김 (재연결 중)'}")
            scr.addstr(2, 0, f"명령 speed {speed:4d}  turn {turn:4d}   -> L {speed - turn:4d}  R {speed + turn:4d}")
            st = link.status
            if st:
                for j, row in enumerate(fmt_status(st, link.status_age()).split("\n")):
                    scr.addstr(4 + j, 0, row)
            scr.addstr(10, 0, "최근 OpenCR 메시지:")
            for j, line in enumerate(_recent[-5:]):
                scr.addstr(11 + j, 2, line[:100])
            scr.refresh()
            time.sleep(0.05)

    _quiet.set()
    try:
        curses.wrapper(ui)
    finally:
        link.stop_drive()
        _quiet.clear()
        print("teleop 종료 (정지)")


def watch_loop(link: RemoLink, flag: threading.Event) -> None:
    while True:
        flag.wait()
        if not _quiet.is_set():
            print_status(link)
        time.sleep(1.0)


def main() -> None:
    logging.basicConfig(level=logging.WARNING, format="  (%(levelname)s) %(message)s")
    port = sys.argv[1] if len(sys.argv) > 1 else None

    link = RemoLink(port=port, on_line=on_line, on_connection=on_conn).start()
    print("OpenCR 찾는 중 ...")
    if not link.wait_connected(10):
        print("10초 안에 연결 안 됨. 계속 재시도하니까 USB/전원/펌웨어(ecc5) 확인해봐.")

    watching = threading.Event()
    threading.Thread(target=watch_loop, args=(link, watching), daemon=True).start()
    print(__doc__.split("명령")[1] if "명령" in __doc__ else "")

    try:
        while True:
            try:
                cmd = input("remo> ").strip()
            except EOFError:
                break
            if not cmd:
                continue
            if cmd in ("quit", "exit", "q"):
                break
            if cmd == "help":
                print(__doc__)
            elif cmd == "teleop":
                teleop(link)
            elif cmd == "f":
                link.set_vel(DRIVE, DRIVE)
            elif cmd == "b":
                link.set_vel(-DRIVE, -DRIVE)
            elif cmd in ("s", "0"):
                link.stop_drive()
            elif cmd in TURN_CMDS:
                link.set_vel(*TURN_CMDS[cmd])
            elif cmd.startswith(("m ", "lr ", "v ")):
                try:
                    a, b = (int(x) for x in cmd.split()[1:3])
                except ValueError:
                    print("형식: m 왼 오  /  v 속도 회전")
                    continue
                if cmd.startswith("v "):
                    l, r = a - b, a + b                 # 팀원 펌웨어 arcade 와 같은 식
                    k = max(abs(l), abs(r), 255) / 255   # 255 넘으면 같은 비율로 줄임
                    link.set_vel(l / k, r / k)
                else:
                    link.set_vel(a, b)
            elif cmd.lstrip("-").isdigit():
                link.set_vel(int(cmd), int(cmd))
            elif cmd == "st":
                print_status(link)
            elif cmd == "watch":
                (watching.clear if watching.is_set() else watching.set)()
            else:
                if not link.send(cmd):
                    print("  (연결 안 돼서 못 보냄)")
    except KeyboardInterrupt:
        pass
    finally:
        print("정지 보내고 종료")
        link.close()


if __name__ == "__main__":
    main()
