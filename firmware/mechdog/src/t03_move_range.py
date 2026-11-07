# t03_move_range.py — move() 파라미터 범위와 반복 호출 주기 확인 (P0-2 Step 5, 받침대 위)
#
# ⚠️ 로봇을 받침대 위에 올려 다리가 바닥에 닿지 않게 한 상태에서만 실행한다.
# 실행: python -m mpremote connect COM5 resume run t03_move_range.py
#
# 각 move() 구간 동안 read_all_servo() 로 서보 위치를 읽어 "서보 움직임 폭"을 계산한다.
# step 을 키웠는데 폭이 더 이상 커지지 않으면 내부에서 값이 잘린(clamp) 것으로 판단한다.
# 눈 LED: 빨강 = 정지/대기, 초록 = 동작 중, 파랑 = 끝

import time
import Hiwonder_IIC
from HW_MechDog import MechDog
import sys
sys.modules.pop("logger", None)   # resume 실행 시 예전 logger 가 메모리에 남아 있으므로 새로 불러온다
from logger import Logger

MOVE_MS = 3000
REST_MS = 1500
CASES = [(50, 0), (100, 0), (120, 0), (150, 0), (200, 0),
         (-50, 0), (-100, 0), (-150, 0),
         (50, 20), (50, 30), (50, 40), (50, 60), (0, 30), (1, 30)]
PERIODS_MS = [50, 100, 200, 500]

sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))


def led(r, g, b):
    try:
        sonar.setRGB(0, r, g, b)
    except Exception:
        pass


def servo_vals(dog):
    try:
        v = dog.read_all_servo()
        return [float(x) for x in v]
    except Exception:
        return None


class Span:
    """구간 동안 서보별 최소·최대를 모아 움직임 폭을 계산."""

    def __init__(self):
        self.lo = None
        self.hi = None

    def add(self, v):
        if v is None:
            return
        if self.lo is None:
            self.lo = list(v)
            self.hi = list(v)
            return
        for i, x in enumerate(v):
            if x < self.lo[i]:
                self.lo[i] = x
            if x > self.hi[i]:
                self.hi[i] = x

    def ranges(self):
        if self.lo is None:
            return None
        return [round(h - l) for l, h in zip(self.lo, self.hi)]


dog = MechDog()
led(255, 0, 0)
dog.set_default_pose()
time.sleep(1.5)
print("read_all_servo() sample:", dog.read_all_servo() if hasattr(dog, "read_all_servo") else None)
try:
    print("run_status:", dog.run_status, " pose:", dog.pose)
except Exception as e:
    print("run_status/pose ERR", e)

log = Logger("move-range", calibrate_ms=1000)
results = []

try:
    # 1) 파라미터 범위 ---------------------------------------------------------
    for step, turn in CASES:
        label = "m%d_%d" % (step, turn)
        span = Span()
        err = ""
        led(0, 255, 0)
        log.set_command(label, step, turn)
        try:
            ret = dog.move(step, turn)
        except Exception as e:
            ret = None
            err = str(e)
        t_end = time.ticks_add(time.ticks_ms(), MOVE_MS)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            span.add(servo_vals(dog))
            log.wait(40)
        dog.move(0, 0)
        log.set_command("stop", 0, 0)
        led(255, 0, 0)
        r = span.ranges()
        total = sum(r) if r else None
        results.append((label, ret, err, total, r))
        print("%-10s ret=%s err=%s  servo_range_sum=%s  per_servo=%s" % (label, ret, err or "-", total, r))
        log.wait(REST_MS)

    # 2) 반복 호출 주기 --------------------------------------------------------
    for period in PERIODS_MS:
        label = "repeat%dms" % period
        span = Span()
        led(0, 255, 0)
        log.set_command(label, 50, 0)
        t_end = time.ticks_add(time.ticks_ms(), MOVE_MS + 1000)
        calls = 0
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            dog.move(50, 0)
            calls += 1
            t_next = time.ticks_add(time.ticks_ms(), period)
            while time.ticks_diff(t_next, time.ticks_ms()) > 0:
                span.add(servo_vals(dog))
                log.wait(20)
        dog.move(0, 0)
        log.set_command("stop", 0, 0)
        led(255, 0, 0)
        r = span.ranges()
        print("%-10s calls=%d  servo_range_sum=%s  (m50_0 과 비슷하면 끊김 없음)" % (label, calls, sum(r) if r else None))
        log.wait(REST_MS)
finally:
    dog.move(0, 0)
    dog.set_default_pose()
    log.close()
    led(0, 0, 255)

print("done")
