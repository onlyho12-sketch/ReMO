#!/usr/bin/env python3
"""
RemoLink 통신 테스트 (리눅스/파이). 하드웨어 없이 가짜 OpenCR(pty)로 확인.
    cd ReMO_UI && python3 tests/test_link.py
"""
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from remo_link import RemoLink, Status  # noqa: E402

PORT = "/tmp/fake_opencr_test"
ok_all = True


def check(name, cond):
    global ok_all
    print(("  OK   " if cond else "  FAIL ") + name)
    ok_all &= bool(cond)


def start_fake():
    p = subprocess.Popen([sys.executable, "-u", os.path.join(HERE, "fake_opencr_pty.py"), PORT],
                         stdout=subprocess.PIPE, text=True)
    assert p.stdout.readline().startswith("READY")
    return p


def main():
    # 0) 파서
    st = Status.parse("ST,1234,10,-10,20,-20,1.25,-0.50,0.00,0.00,1,0.0,12.5,nan,-3.0,11,13,4,1")
    check("ST 파싱", st and st.cur_l == 10 and st.ecc_deg[2] is None and st.ecc_safe == [True, True, False, True]
          and st.ecc_online == [True, False, True, True] and st.ecc_error == [False, False, True, False]
          and st.level_on and st.host_mode)
    check("ST 깨진 줄 무시", Status.parse("ST,1,2,3") is None and Status.parse("ST,a,b,c,d,e,f,g,h,i,j,k,l,m,n,o,p,q,r") is None)

    fake = start_fake()
    lines = []
    conn = []
    link = RemoLink(port=PORT, on_line=lines.append, on_connection=lambda ok, m: conn.append(ok)).start()
    try:
        check("핸드셰이크 (id -> ID,ReMO,ecc5+pi2)", link.wait_connected(5) and link.firmware == "ecc5+pi2")
        time.sleep(0.6)
        s = link.status
        check("상태 수신 (st -> Status, yaw 포함)", s is not None and s.ecc_deg[1] == 12.5 and s.yaw_raw is not None and link.status_age() < 0.5)

        link.set_vel(100, -100)
        time.sleep(0.6)
        s = link.status
        check("lr 전송 + 램프 (목표 100/-100)", s.tgt_l == 100 and s.tgt_r == -100 and s.host_mode)

        link.pose(5, 0)
        time.sleep(0.2)
        check("텍스트 명령 (t 5 0) 응답", any(l.startswith("POSE pitch 5.0") for l in lines))
        check("잘못된 명령 거부", link.send("") is False and link.send("e 1\nf") is False)

        # 파이 쪽 vel_timeout
        link.vel_timeout = 0.3
        link.set_vel(80, 80)
        time.sleep(0.9)
        check("vel_timeout: 명령 끊기면 0 전송", link.status.tgt_l == 0 and link.status.tgt_r == 0)
        link.vel_timeout = None

        # 재연결: 가짜 OpenCR 죽였다 살리기 (= USB 뺐다 꽂기)
        link.set_vel(50, 50)
        fake.kill(); fake.wait()
        time.sleep(1.5)
        check("끊김 감지", not link.connected)
        fake = start_fake()
        check("재연결", link.wait_connected(6))
        time.sleep(0.5)
        check("재연결 후 속도 0 부터", link.status is not None and link.status.tgt_l == 0)
    finally:
        link.close()

    # 워치독: 파이 프로그램이 v 보내다가 갑자기 죽은 상황
    out = []
    link2 = RemoLink(port=PORT, status_hz=0).start()
    link2.wait_connected(5)
    link2.set_vel(120, 120)
    time.sleep(0.3)
    link2._stop.set()          # 스레드만 멈춤 (close 처럼 0 을 안 보냄 = 프로세스 죽은 것과 같음)
    link2._thread.join()
    time.sleep(1.0)
    fake.kill()
    out = fake.stdout.read()
    check("OpenCR 워치독 0.5초 정지", "WATCHDOG" in out)

    print("\n전체", "통과" if ok_all else "실패 있음")
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
