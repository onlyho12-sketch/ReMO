#!/usr/bin/env python3
"""
테스트용 가짜 OpenCR (리눅스/파이 전용, pty 사용).
진짜 시리얼 장치처럼 /tmp/fake_opencr 를 만들어서 RemoLink 가 실제 시리얼 경로로 붙게 함.

    python3 tests/fake_opencr_pty.py &      # /tmp/fake_opencr 생성
    python3 remo_cli.py /tmp/fake_opencr

ecc5 펌웨어의 통신 부분만 흉내: id / hb / v / st / 워치독 0.5초 / 그 외 줄은 받은 대로 기록.
받은 명령은 stdout 에 'RX <줄>' 로 찍어서 테스트에서 확인 가능.
"""
import os
import pty
import sys
import time
import tty

LINK = sys.argv[1] if len(sys.argv) > 1 else "/tmp/fake_opencr"


def main():
    master, slave = pty.openpty()
    tty.setraw(slave)
    name = os.ttyname(slave)
    try:
        os.unlink(LINK)
    except FileNotFoundError:
        pass
    os.symlink(name, LINK)
    os.set_blocking(master, False)
    print(f"READY {LINK} -> {name}", flush=True)

    def say(s):
        try:
            os.write(master, (s + "\n").encode())
        except OSError:
            pass

    say("ReMO ready ecc5+pi2")
    yaw = 30.0   # raw IMU yaw (deg). 'lr' 로 좌우 차이를 주면 돌아가는 척
    t0 = time.monotonic()
    tgt = [0, 0]
    cur = [0, 0]
    host = False
    last = 0.0
    buf = b""
    last_ramp = time.monotonic()
    while True:
        now = time.monotonic()
        try:
            data = os.read(master, 1024)
        except BlockingIOError:
            data = b""
        except OSError:
            data = b""
        buf += data
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            s = raw.decode(errors="replace").strip()
            if not s:
                continue
            print("RX", s, flush=True)
            if host:
                last = now
            if s == "id":
                say("ID,ReMO,ecc5+pi2")
            elif s == "hb":
                host, last = True, now
            elif s.startswith("lr "):
                host, last = True, now
                l, r = (int(x) for x in s.split()[1:3])
                tgt = [l, r]
            elif s == "st":
                say(f"ST,{int((now-t0)*1000)},{cur[0]},{cur[1]},{tgt[0]},{tgt[1]},1.25,-0.50,0.00,0.00,0,"
                    f"0.0,12.5,nan,-3.0,11,13,4,{int(host)},{yaw:.2f}")
            elif s == "t 5.00 0.00":
                say("POSE pitch 5.0 roll 0.0 h auto -> FL 104.5  FR 104.5  RL 0.0  RR 0.0")
        if host and now - last > 0.5:
            if any(tgt):
                say("WD,STOP (파이 응답 끊김 -> 정지)")
                print("WATCHDOG", flush=True)
            tgt = [0, 0]
            last = now
        if now - last_ramp >= 0.01:
            yaw += (cur[1] - cur[0]) * 0.002   # 오른쪽이 빠르면 좌회전 = yaw 증가
            for k in range(2):
                cur[k] += max(-5, min(5, tgt[k] - cur[k]))
            last_ramp = now
        time.sleep(0.002)


if __name__ == "__main__":
    main()
