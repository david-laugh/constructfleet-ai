# t04_speed.py — 지면 직진·후진 속도 측정 (P0-2 Step 8, 실험장)
#
# 로봇이 시도(trial)마다 손 신호를 기다렸다가 → 정지 상태로 gyro 보정 → 시작 신호(LED 흰색 + 비프)
# → move(step, 0) 을 정해진 시간 동안 실행 → 정지 → 미끄러짐 기록, 을 반복한다.
# 시도마다 /logs/s8-<이름>-r<회차>.csv 가 따로 저장된다. 이동 거리는 정지 후 줄자로 잰다
# (거리 d: 0 m 선 → 같은 발, 옆 벗어남 e: 가운데 선 → 같은 발).
#
# 준비 (한 번):
#   python -m mpremote connect COM5 resume cp logger.py :logger.py
# 실행:
#   python -m mpremote connect COM5 resume run t04_speed.py
#   → LED 가 파랑이 되면 USB 케이블을 뽑는다 (전원 스위치는 그대로 ON).
#   ※ 케이블을 뽑았을 때 로봇이 재부팅되면(LED 꺼짐) 대신 main.py 로 올려서 쓴다:
#       python -m mpremote connect COM5 resume cp t04_speed.py :main.py
#     측정이 끝나면 원래대로:  python -m mpremote connect COM5 resume cp main_dev.py :main.py
#
# 손 신호: 로봇 눈(초음파) 앞 5 cm 정도에 손을 0.5 초 대고 있다가 치운다.
#
# 눈 LED
#   파랑        다음 시도 대기 (로봇을 출발 위치에 놓고 손 신호)
#   노랑 깜빡   3 초 카운트다운 → 손을 떼고 물러난다
#   노랑        gyro 보정 2 초 (로봇에 손대지 않기)
#   흰색 + 비프 시작 신호 (영상 동기화 기준)
#   초록        걷는 중
#   빨강        정지·기록 중 → 끝나면 로봇을 출발 위치로 옮긴다 (3 초간 손 신호 무시)
#   보라        계획한 시도를 모두 마침
#
# 걷는 중 앞 10 cm 안에 물체가 잡히면 즉시 멈추고 로그에 abort 를 남긴다.

import time
import sys

import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

sys.modules.pop("logger", None)   # resume 실행 시 예전 logger 가 메모리에 남아 있으므로 새로 불러온다
from logger import Logger

# ---- 측정 계획 ----------------------------------------------------------------
# PLAN 을 바꿔서 실행한다.
#   "probe"  : step 50 으로 4 초 1 회. 속도가 대략 얼마인지 먼저 본다 (실험장을 넘지 않는지 확인)
#   "speed"  : 전진 50/100, 후진 -50/-100 을 각각 짧게·길게(DURATIONS_MS) × 3 회 = 24 회
#   "back"   : speed 의 후진 12 회만 (back50/back100 × 2 s/4 s × 3 회)
#   "linear" : step 50 으로 2 / 5 / 10 초 × 3 회 (선택. 10 초는 실험장을 넘을 수 있음)
#   "turn"   : 제자리 회전 move(0, ±30). 좌(+)·우(-) × 2 s/4 s × 3 회 = 12 회 (Step 9)
#   "rturn"  : 우회전 move(0, -30) 4 s × 3 회. 회전 중 밀림을 줄자로 재기 위한 재측정
PLAN = "rturn"
TURN = 30
REPS = 3
DURATIONS_MS = (2000, 4000)   # probe 결과를 보고 2 m 를 넘지 않게 조정

SETTLE_MS = 1500     # 정지 후 기록 시간 (미끄러짐, 흔들림)
WAVE_CM = 8          # 손 신호 거리
WAVE_HOLD_MS = 500
LOCKOUT_MS = 3000    # 시도 직후 손 신호를 무시하는 시간 (로봇을 옮기는 동안)
ABORT_CM = 10        # 걷는 중 이보다 가까우면 비상 정지


def build_plan():
    if PLAN == "probe":
        return [("fwd50", 50, 0, 4000, 1)]
    if PLAN in ("speed", "back"):
        # "back" : speed 계획의 후진 12 회만 (중간에 끊겼을 때 후진부터 다시)
        # step 마다 짧게·길게 두 번 걷는다. 멈춘 위치를 줄자로 재면
        #   속도 = (긴 거리 - 짧은 거리) / (긴 시간 - 짧은 시간)   ← 출발·정지 손실이 빠진 순수 속도
        #   출발·정지 손실 = 두 점을 이은 직선의 절편
        # 을 함께 구할 수 있다 (시간-거리 비례 확인도 겸함).
        out = []
        steps = (("fwd50", 50), ("fwd100", 100), ("back50", -50), ("back100", -100))
        if PLAN == "back":
            steps = steps[2:]
        for name, step in steps:
            for ms in DURATIONS_MS:
                out.append(("%s-%ds" % (name, ms // 1000), step, 0, ms, REPS))
        return out
    if PLAN == "linear":
        return [("lin50-%ds" % (ms // 1000), 50, 0, ms, REPS) for ms in (2000, 5000, 10000)]
    if PLAN == "rturn":
        return [("right%d-4s-drift" % TURN, 0, -TURN, 4000, REPS)]
    if PLAN == "turn":
        # 회전각은 IMU yaw 로 자동 기록. 줄자로는 몸 중심이 출발점에서 밀린 거리만 잰다.
        out = []
        for name, turn in (("left%d" % TURN, TURN), ("right%d" % TURN, -TURN)):
            for ms in DURATIONS_MS:
                out.append(("%s-%ds" % (name, ms // 1000), 0, turn, ms, REPS))
        return out
    raise ValueError("unknown PLAN " + PLAN)


# ---- 장치 ---------------------------------------------------------------------
sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))
buzzer = Hiwonder.Buzzer()


def led(r, g, b):
    try:
        sonar.setRGB(0, r, g, b)
    except Exception:
        pass


def dist_cm():
    try:
        d = sonar.getDistance()
        return d if 0 < d <= 500 else 999
    except Exception:
        return 999


def beep(freq=2000, ms=150):
    try:
        buzzer.playTone(freq, ms, False)
    except Exception:
        pass


def wait_wave():
    """손을 WAVE_CM 안에 WAVE_HOLD_MS 이상 댔다가 치우면 반환."""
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


def run_trial(dog, name, step, turn, ms, rep):
    session = "s8-%s-r%d" % (name, rep)
    print("[%s] step=%d turn=%d %d ms : 로봇을 출발 위치에 놓고 손 신호" % (session, step, turn, ms))
    wait_wave()
    countdown()
    led(255, 160, 0)
    log = Logger(session, calibrate_ms=2000)          # 이 2 초 동안 로봇에 손대지 않기
    log.note("plan=%s step=%d turn=%d duration_ms=%d rep=%d" % (PLAN, step, turn, ms, rep))

    # 시작 신호: 이 행의 t_ms 가 영상의 비프·흰 LED 순간과 같다
    log.note("sync")
    led(255, 255, 255)
    beep()
    log.wait(500)

    aborted = False
    led(0, 255, 0)
    try:
        log.autoflush = False                         # 움직이는 동안 flash flush 금지
        log.set_command(name, step, turn)
        dog.move(step, turn)
        t_end = time.ticks_add(time.ticks_ms(), ms)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            log.poll()
            if step > 0 and log.sonar_cm is not None and log.sonar_cm < ABORT_CM:
                aborted = True
                break
            time.sleep_ms(5)
    finally:
        dog.move(0, 0)
        log.set_command("stop", 0, 0)
        log.autoflush = True
    led(255, 0, 0)
    if aborted:
        log.note("abort sonar<%dcm" % ABORT_CM)
        beep(600, 400)
    log.wait(SETTLE_MS)
    path = log.close()
    print("  saved", path, "ABORT" if aborted else "")
    time.sleep_ms(LOCKOUT_MS)
    return path


def main():
    plan = build_plan()
    total = sum(p[4] for p in plan)
    print("PLAN=%s, %d trials:" % (PLAN, total))
    for p in plan:
        print("  %-12s step=%4d turn=%4d  %5d ms  x%d" % p)

    dog = MechDog()
    time.sleep(1)
    dog.set_default_pose()
    time.sleep(1.5)
    print("이제 USB 케이블을 뽑아도 된다 (LED 파랑 = 대기).")

    saved = []
    for name, step, turn, ms, reps in plan:
        for rep in range(1, reps + 1):
            saved.append(run_trial(dog, name, step, turn, ms, rep))

    led(160, 0, 255)
    beep(1500, 100)
    time.sleep_ms(150)
    beep(1500, 100)
    print("DONE", len(saved), "files:")
    for p in saved:
        print("  ", p)


main()
