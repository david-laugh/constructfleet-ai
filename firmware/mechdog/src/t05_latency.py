# t05_latency.py — 반응 지연 측정 (P0-2 Step 10, 실험장)
#
# move() 를 부른 시각 → IMU 가 흔들리기 시작한 시각 = 출발 지연
# move(0,0) 을 부른 시각 → IMU 흔들림이 가라앉은 시각 = 정지 지연
# 을 로봇 IMU 만으로 잰다 (카메라·줄자 불필요). 움직이는 동안에는 RAM 에만 기록하고
# (flash 쓰기 중 정지 문제 회피, 2026-11-09), 시도가 끝난 뒤 /logs/s10-<이름>-r<회차>.csv 로 저장한다.
#
# 실행 (케이블 없이):
#   python -m mpremote connect COM5 resume cp t05_latency.py :main.py
#   → USB 뽑고 전원 껐다 켜기 → LED 파랑에서 손 신호
#   측정 후 복원: python -m mpremote connect COM5 resume cp main_dev.py :main.py
#
# 눈 LED / 손 신호는 t04_speed.py 와 같다.
#   파랑 대기 → 노랑 깜빡 카운트다운 → 노랑 정지 기준 측정(1 s) → 초록 걷기 → 빨강 정지·기록·저장
#   → 보라 + 띠디 = 전부 끝
#
# CSV 열: t_ms(시도 기준), gx, gy, gz [deg/s], ax, ay, az [m/s^2]
#   note 행: t_cmd_ms, t_cmd_ret_ms(move() 반환), t_stop_ms, t_stop_ret_ms, 자동 판정 결과

import time
import os
import array
import math

import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

PLAN = [("fwd50-2s", 50, 0, 2000, 5), ("fwd100-2s", 100, 0, 2000, 5)]
PERIOD_MS = 10        # 샘플 간격 목표
PRE_MS = 1000         # 명령 전 정지 기준 구간
POST_MS = 1500        # 정지 명령 후 기록 구간
THRESH_K = 6.0        # 정지 기준 구간 평균 + K*표준편차 를 넘으면 "움직임"
THRESH_MIN = 8.0      # 문턱 최소값 [deg/s]
QUIET_MS = 200        # 이 시간 동안 문턱 아래면 "멈춤"

WAVE_CM = 8
WAVE_HOLD_MS = 500
LOCKOUT_MS = 3000
LOG_DIR = "/logs"

sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))
buzzer = Hiwonder.Buzzer()
imu = Hiwonder_IIC.MPU()


def led(r, g, b):
    try:
        sonar.setRGB(0, r, g, b)
    except Exception:
        pass


def beep(freq=2000, ms=150):
    try:
        buzzer.playTone(freq, ms, False)
    except Exception:
        pass


def dist_cm():
    try:
        d = sonar.getDistance()
        return d if 0 < d <= 500 else 999
    except Exception:
        return 999


def wait_wave():
    led(0, 0, 255)
    t_near = None
    while True:
        d = dist_cm()
        now = time.ticks_ms()
        if d < WAVE_CM:
            if t_near is None:
                t_near = now
        else:
            if t_near is not None and time.ticks_diff(now, t_near) >= WAVE_HOLD_MS:
                return
            t_near = None
        time.sleep_ms(50)


def countdown(sec=3):
    for _ in range(sec * 2):
        led(255, 160, 0)
        time.sleep_ms(250)
        led(0, 0, 0)
        time.sleep_ms(250)


class Buf:
    def __init__(self, n):
        self.n = 0
        self.t = array.array("i", [0] * n)
        self.v = [array.array("f", [0.0] * n) for _ in range(6)]

    def sample(self, t0):
        if self.n >= len(self.t):
            return
        g = imu.read_gyro_data()
        a = imu.read_accel_data()
        i = self.n
        self.t[i] = time.ticks_diff(time.ticks_ms(), t0)
        for k in range(3):
            self.v[k][i] = g[k]
            self.v[3 + k][i] = a[k]
        self.n += 1


def record_until(buf, t0, t_end):
    nxt = time.ticks_ms()
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        buf.sample(t0)
        nxt = time.ticks_add(nxt, PERIOD_MS)
        d = time.ticks_diff(nxt, time.ticks_ms())
        if d > 0:
            time.sleep_ms(d)


def mag(buf, i):
    return abs(buf.v[0][i]) + abs(buf.v[1][i]) + abs(buf.v[2][i])


def analyse(buf, t_cmd, t_stop):
    """정지 기준 구간으로 문턱을 정하고 출발·정지 시각을 자동 판정."""
    base = [mag(buf, i) for i in range(buf.n) if buf.t[i] < t_cmd]
    m = sum(base) / len(base)
    sd = math.sqrt(sum((x - m) ** 2 for x in base) / len(base))
    th = max(m + THRESH_K * sd, m + THRESH_MIN)
    t_on = None
    for i in range(buf.n):
        if buf.t[i] >= t_cmd and mag(buf, i) > th:
            t_on = buf.t[i]
            break
    t_off = None
    last_move = None
    for i in range(buf.n):
        if buf.t[i] >= t_stop and mag(buf, i) > th:
            last_move = buf.t[i]
    if last_move is not None and buf.t[buf.n - 1] - last_move >= QUIET_MS:
        t_off = last_move
    return th, t_on, t_off


def save(buf, session, notes):
    try:
        os.mkdir(LOG_DIR)
    except OSError:
        pass
    path = "%s/%s.csv" % (LOG_DIR, session)
    i = 1
    while True:
        try:
            os.stat(path)
            path = "%s/%s-%d.csv" % (LOG_DIR, session, i)
            i += 1
        except OSError:
            break
    with open(path, "w") as f:
        f.write("t_ms,gx,gy,gz,ax,ay,az\n")
        for n in notes:
            f.write("#,%s\n" % n)
        for i in range(buf.n):
            f.write("%d,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f\n" % (
                buf.t[i], buf.v[0][i], buf.v[1][i], buf.v[2][i],
                buf.v[3][i], buf.v[4][i], buf.v[5][i]))
    return path


def run_trial(dog, name, step, turn, ms, rep):
    session = "s10-%s-r%d" % (name, rep)
    print("[%s] 손 신호 대기" % session)
    wait_wave()
    countdown()
    led(255, 160, 0)
    buf = Buf((PRE_MS + ms + POST_MS) // PERIOD_MS + 50)
    t0 = time.ticks_ms()
    record_until(buf, t0, time.ticks_add(t0, PRE_MS))

    led(0, 255, 0)
    beep()
    t_cmd = time.ticks_diff(time.ticks_ms(), t0)
    try:
        dog.move(step, turn)
        t_cmd_ret = time.ticks_diff(time.ticks_ms(), t0)
        record_until(buf, t0, time.ticks_add(t0, t_cmd + ms))
    finally:
        t_stop = time.ticks_diff(time.ticks_ms(), t0)
        dog.move(0, 0)
        t_stop_ret = time.ticks_diff(time.ticks_ms(), t0)
    led(255, 0, 0)
    record_until(buf, t0, time.ticks_add(t0, t_stop + POST_MS))

    th, t_on, t_off = analyse(buf, t_cmd, t_stop)
    start_lat = None if t_on is None else t_on - t_cmd
    stop_lat = None if t_off is None else t_off - t_stop
    notes = [
        "plan=%s step=%d turn=%d duration_ms=%d rep=%d" % (name, step, turn, ms, rep),
        "t_cmd_ms=%d t_cmd_ret_ms=%d t_stop_ms=%d t_stop_ret_ms=%d" % (t_cmd, t_cmd_ret, t_stop, t_stop_ret),
        "thresh=%.1f start_latency_ms=%s stop_latency_ms=%s samples=%d" % (th, start_lat, stop_lat, buf.n),
    ]
    path = save(buf, session, notes)
    print("  start %s ms, stop %s ms, samples %d -> %s" % (start_lat, stop_lat, buf.n, path))
    time.sleep_ms(LOCKOUT_MS)


def main():
    print("PLAN:", PLAN)
    dog = MechDog()
    time.sleep(1)
    dog.set_default_pose()
    time.sleep(1.5)
    for name, step, turn, ms, reps in PLAN:
        for rep in range(1, reps + 1):
            run_trial(dog, name, step, turn, ms, rep)
    led(160, 0, 255)
    beep(1500, 100)
    time.sleep_ms(150)
    beep(1500, 100)
    print("DONE")


main()
