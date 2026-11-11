# posture_sweep.py — 몸 높이별 전진 거리 측정 (P0-3 ③ 밀기용 자세 찾기, MicroPython, USB 로 실행)
#
# 배경 (2026-11-10): 공(지름 약 5 cm)이 몸 아래(지면에서 약 7 cm)로 들어가 밀리지 않는다.
#   transform([0,0,-25]) 로 낮추면 공이 끼고, 공이 없어도 숙인 자세로는 앞으로 잘 못 간다.
#   -> 공을 밀 만큼 낮으면서도 걸을 수 있는 높이를 찾는다.
#
# 방법: 로봇 정면 약 50 cm 앞에 상자/책을 세운다 (공은 치운다).
#   각 설정마다: 기본 자세에서 초음파 거리 d0 -> 자세 적용 -> 걷기 -> 정지 -> 기본 자세에서 d1.
#   전진 = d0 - d1. 다음 설정 전에 기본 자세로 뒤로 걸어 대략 제자리로 돌아온다.
#   (초음파는 얼굴에 있어 자세를 숙이면 바닥을 볼 수 있으므로, 거리는 항상 기본 자세에서 잰다.)
#
# 실행: python -m mpremote connect COM4 resume run posture_sweep.py
# 초음파 단위는 cm 로 추정 (Member 01: 자로 검증 전). 1차 목록은 2026-11-10 실기 실행함.

import time
import Hiwonder_IIC
from HW_MechDog import MechDog

WALK_MS = 2000
BACK_SPEED_CM_S = 6.8          # P0-2 보정표 back50
# (이름, 높이 z [mm, 음수 = 낮춤], 앞뒤 기울기 pitch [deg], step)
# 1차 (2026-11-10 실기, 2 s 전진): base 15.4 / z-10 16.4 / z-15 12.3 / z-20 3.5 / z-25 0.8 / z-25 step100 0.7 cm
#   -> 15 mm 까지는 걸을 수 있다. 하지만 몸 바닥(약 5.7 cm)이 공(약 5 cm)보다 높다.
# 2차 (2026-11-11 실기): base 18.3 / z-15 p+10 10.7 / z-15 p-10 -7.0 / z-10 p+15 7.1 / z-10 p-15 7.4 cm
#   pitch + = 머리 숙임 (관찰 확인). z-15 p+10 은 걸을 수 있지만 공 위로 지나감.
# 3차: 덜 낮추고 머리를 더 숙인다. 17° 는 출고 앱 한계, 22° 는 그 밖 (사용자 승인, 넘어짐 감지 시 중단)
CONFIGS = [
    ("base", 0, 0, 50),
    ("z0 p+12", 0, 12, 50),
    ("z0 p+17", 0, 17, 50),
    ("z0 p+22", 0, 22, 50),
    ("z-10 p+12", -10, 12, 50),
    ("z-10 p+17", -10, 17, 50),
    ("z-10 p+22", -10, 22, 50),
]
TIP_LIMIT_DEG = 35      # IMU roll/pitch 가 이보다 크면 넘어지는 중으로 보고 중단

dog = MechDog()
sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))
imu = Hiwonder_IIC.MPU()   # 공유 IMU (MechDog() 가 이미 QMI8658 을 씀)


def dist_cm():
    """초음파 5회 중앙값. 측정 실패 값(> 500, 예: 6142.3)은 버린다."""
    xs = []
    for _ in range(7):
        try:
            d = sonar.getDistance()
            if 0 < d <= 500:
                xs.append(d)
        except Exception:
            pass
        time.sleep_ms(60)
    if not xs:
        return None
    xs.sort()
    return xs[len(xs) // 2]


def default_pose():
    dog.set_default_pose(duration=600)
    time.sleep_ms(1000)


def run():
    results = []
    default_pose()
    for name, z, pitch, step in CONFIGS:
        d0 = dist_cm()
        if d0 is None or d0 < 15:
            print("STOP: front object too close or not seen (d0=%s)" % d0)
            break
        if z or pitch:
            try:
                dog.transform([0, 0, z], [0, pitch, 0], 800)
            except Exception as e:
                print("%-14s transform error: %s -> skip" % (name, e))
                continue
            time.sleep_ms(1000)
            try:
                ang = imu.read_angle()   # [roll, pitch] (Member 01 확인)
                print("%-14s posture imu roll=%.1f pitch=%.1f servo=%s" % (name, ang[0], ang[1], dog.read_all_servo()))
                if abs(ang[0]) > TIP_LIMIT_DEG or abs(ang[1]) > TIP_LIMIT_DEG:
                    print("TIP: tilt too large -> abort")
                    break
            except Exception as e:
                print("imu read failed:", e)
        dog.move(step, 0)
        tipped = False
        t_end = time.ticks_add(time.ticks_ms(), WALK_MS)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            try:
                ang = imu.read_angle()
                if abs(ang[0]) > TIP_LIMIT_DEG or abs(ang[1]) > TIP_LIMIT_DEG:
                    tipped = True
                    break
            except Exception:
                pass
            time.sleep_ms(50)
        dog.move(0, 0)
        if tipped:
            print("%-14s TIP while walking -> abort" % name)
            break
        time.sleep_ms(600)
        default_pose()
        d1 = dist_cm()
        adv = None if d1 is None else d0 - d1
        results.append((name, d0, d1, adv))
        print("%-14s d0=%s d1=%s advance_cm=%s" % (name, d0, d1, None if adv is None else round(adv, 1)))
        # 대략 제자리로: 기본 자세로 뒤로
        if adv and adv > 1:
            dog.move(-50, 0)
            time.sleep_ms(int(adv / BACK_SPEED_CM_S * 1000))
            dog.move(0, 0)
            time.sleep_ms(800)
    default_pose()
    print("--- summary (advance in %d ms) ---" % WALK_MS)
    for name, d0, d1, adv in results:
        print("%-14s %s cm" % (name, None if adv is None else round(adv, 1)))


try:
    run()
finally:
    dog.move(0, 0)
