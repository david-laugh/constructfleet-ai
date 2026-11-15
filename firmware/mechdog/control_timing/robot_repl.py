"""로봇 보드를 REPL(>>>) 상태로 확실히 멈춘다. main.py(mqtt_robot)가 접속 재시도로 막혀 있어도 되게
보드를 하드 리셋(RTS)한 직후 Ctrl+C 를 계속 보낸다. 성공하면 exit 0.
사용: python robot_repl.py COM5
"""
import sys
import time

import serial

port = sys.argv[1]
for attempt in range(1, 4):
    s = serial.Serial(port, 115200, timeout=0.05)
    # 1차: 그냥 Ctrl+C (보드가 놀고 있으면 바로 됨)
    buf = b""
    for _ in range(20):
        s.write(b"\x03")
        time.sleep(0.05)
        buf += s.read(512)
    if buf.rstrip().endswith(b">>>") or b">>> " in buf[-50:]:
        print("repl ok (ctrl-c)")
        s.close()
        sys.exit(0)
    # 2차: 하드 리셋 후 부팅 중 Ctrl+C
    s.dtr = False
    s.rts = True
    time.sleep(0.2)
    s.rts = False
    t0 = time.time()
    buf = b""
    while time.time() - t0 < 6:
        s.write(b"\x03")
        time.sleep(0.05)
        buf += s.read(1024)
        if buf.rstrip().endswith(b">>>"):
            break
    s.close()
    if buf.rstrip().endswith(b">>>"):
        print("repl ok (reset + ctrl-c, attempt %d)" % attempt)
        sys.exit(0)
    print("attempt %d: no prompt, last bytes: %r" % (attempt, buf[-120:]))
sys.exit(1)
