# P0-2 Step 5: MechDog SDK 실기 확인 스크립트 (MicroPython, 로봇에서 실행)
#
# 실행:  python -m mpremote connect COM5 resume run t01_sdk_check.py
#   ⚠️ 반드시 `resume` 을 붙입니다. 이 펌웨어는 mpremote 의 soft reset 에서 크래시(Guru Meditation) 후 재부팅됩니다.
#   연결이 안 되면 먼저 REPL 에서 Ctrl+C 로 기본 프로그램(main.py, BLE 앱 제어)을 멈춥니다.
# 결과는 화면에 출력됩니다. 출력 전체를 복사해서 보고서에 붙이면 됩니다.
#
# 안전: RUN_MOTION = True 로 바꾸기 전에 로봇을 받침대 위에 올려 다리가 바닥에 닿지 않게 하세요.

import time

RUN_MOTION = False      # True: move() 범위 테스트 (받침대 위에서만!)
RUN_ACTIONS = False     # True: Action Group 15개 실행 시간 측정 (넓은 바닥에서)
IMU_WATCH_SEC = 15      # 이 시간 동안 IMU 값을 출력합니다. 그동안 로봇을 손으로 천천히 90° 돌려 보세요.


def section(title):
    print("\n========== " + title + " ==========")


def public_names(obj):
    return [n for n in dir(obj) if not n.startswith("_")]


# 1) 시스템 정보 --------------------------------------------------------------
section("1. system")
try:
    import sys, os
    print("implementation:", sys.implementation)
    print("platform:", sys.platform)
    print("uname:", os.uname())
    print("files on robot:", os.listdir())
except Exception as e:
    print("ERROR:", e)

# 2) Wi-Fi 가능 여부 -----------------------------------------------------------
section("2. network (Wi-Fi)")
try:
    import network
    print("import network: OK")
    print("network names:", public_names(network))
    sta = network.WLAN(network.STA_IF)
    print("STA active:", sta.active())
except Exception as e:
    print("import network FAILED:", e)

# 3) SDK에 어떤 함수가 있는지 (문서에 없는 함수 찾기) -------------------------
section("3. SDK API list")
import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

mechdog = MechDog()
print("MechDog:", public_names(mechdog))
print("Hiwonder:", public_names(Hiwonder))
print("Hiwonder_IIC:", public_names(Hiwonder_IIC))

i2c1 = Hiwonder_IIC.IIC(1)

# 4) 배터리 --------------------------------------------------------------------
section("4. battery")
try:
    print("Battery_power():", Hiwonder.Battery_power())
except Exception as e:
    print("ERROR:", e)

# 5) 초음파 --------------------------------------------------------------------
section("5. ultrasonic (손을 앞에 10cm, 30cm 두고 값 비교)")
try:
    sonar = Hiwonder_IIC.I2CSonar(i2c1)
    print("I2CSonar API:", public_names(sonar))
    for _ in range(10):
        print("getDistance():", sonar.getDistance())
        time.sleep(0.3)
except Exception as e:
    print("ERROR:", e)

# 6) IMU: yaw 를 얻을 수 있는지 -----------------------------------------------
section("6. IMU (지금부터 로봇을 손으로 천천히 좌회전 90도 돌려 보세요)")
# 이 보드의 IMU 는 QMI8658 입니다 (문서의 MPU6050 아님).
# read_angle() 은 [roll, pitch] 만 반환 → yaw 는 gyro z 를 적분해서 구합니다.
try:
    imu = Hiwonder_IIC.MPU()   # 공유 QMI8658 재사용 (QMI8658() 를 새로 만들면 스레드가 늘어남)
    print("QMI8658 API:", public_names(imu))
    # 정지 상태에서 2초간 bias 측정
    n = 0; bias = 0.0
    t_end = time.ticks_add(time.ticks_ms(), 2000)
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        bias += imu.read_gyro_data()[2]; n += 1
        time.sleep_ms(10)
    bias /= n
    print("gyro z bias (%d samples): %.4f" % (n, bias))
    yaw = 0.0
    t_prev = time.ticks_ms()
    t_end = time.ticks_add(t_prev, IMU_WATCH_SEC * 1000)
    k = 0
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        g = imu.read_gyro_data()
        now = time.ticks_ms()
        yaw += (g[2] - bias) * time.ticks_diff(now, t_prev) / 1000.0
        t_prev = now
        k += 1
        if k % 25 == 0:
            print("angle=%s gyro=%s yaw_integrated=%.1f" % (imu.read_angle(), g, yaw))
        time.sleep_ms(10)
    print("FINAL yaw_integrated = %.1f  (90도 돌렸다면 약 90이면 단위 deg/s, 약 1.57이면 rad/s)" % yaw)
except Exception as e:
    print("ERROR:", e)

# 7) move() 범위 테스트 (받침대 위에서만) --------------------------------------
section("7. move() range")
if RUN_MOTION:
    mechdog.set_default_pose()
    time.sleep(2)
    for step, turn in [(50, 0), (100, 0), (120, 0), (150, 0), (-100, 0), (-150, 0), (50, 30), (50, 40), (0, 30), (1, 30)]:
        try:
            print("move(%d, %d) ..." % (step, turn))
            mechdog.move(step, turn)
            time.sleep(3)
            mechdog.move(0, 0)
            time.sleep(1.5)
            print("  -> no error (보폭/회전이 눈으로 커졌는지 메모하세요)")
        except Exception as e:
            print("  -> ERROR:", e)
    # 반복 호출 주기 테스트: 걸음이 끊기는지 관찰
    for period_ms in (50, 100, 200):
        print("repeat move(50,0) every %d ms for 4 s" % period_ms)
        t_end = time.ticks_add(time.ticks_ms(), 4000)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            mechdog.move(50, 0)
            time.sleep_ms(period_ms)
        mechdog.move(0, 0)
        time.sleep(1.5)
else:
    print("skipped (RUN_MOTION = False)")

# 8) Action Group 실행 시간 ----------------------------------------------------
section("8. action groups")
ACTIONS = ["left_foot_kick", "right_foot_kick", "stand_four_legs", "sit_dowm", "go_prone",
           "handshake", "scrape_a_bow", "nodding_motion", "boxing", "stretch_oneself",
           "pee", "press_up", "rotation_pitch", "rotation_roll"]
# stand_two_legs 는 넘어질 수 있어 제외했습니다. 필요하면 손으로 받치고 따로 실행하세요.
if RUN_ACTIONS:
    for name in ACTIONS:
        try:
            mechdog.set_default_pose()
            time.sleep(1.5)
            t0 = time.ticks_ms()
            ret = mechdog.action_run(name)
            t_call = time.ticks_diff(time.ticks_ms(), t0)
            print("%-16s return=%s  call_ms=%d  (call_ms가 작으면 비동기 실행 → 영상으로 시간 측정)" % (name, ret, t_call))
            time.sleep(4)
        except Exception as e:
            print("%-16s ERROR: %s" % (name, e))
    mechdog.set_default_pose()
else:
    print("skipped (RUN_ACTIONS = False)")

section("done")
