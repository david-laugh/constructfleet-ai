# logger.py — MechDog 측정용 로거 (MicroPython, 로봇에서 실행)
#
# 로봇이 움직이는 동안 명령, IMU(gyro z, 적분 yaw, roll/pitch), 초음파, 배터리를
# 시간과 함께 로봇 플래시의 /logs/<session>.csv 에 기록한다.
# 케이블 없이 측정한 뒤, 다시 연결해서 PC 로 가져온다.
#
# 로봇에 올리기 (한 번):
#   python -m mpremote connect COM5 resume cp logger.py :logger.py
# 로그 가져오기:
#   python -m mpremote connect COM5 resume ls :logs
#   python -m mpremote connect COM5 resume cp :logs/<파일>.csv .
#
# 사용 예:
#   from logger import Logger, run_move
#   log = Logger("speed-step50")          # 2초간 gyro bias 측정 (로봇을 가만히 둘 것)
#   run_move(mechdog, log, 50, 0, 5000)   # move(50,0) 5초 → 정지, 전 구간 기록
#   log.close()
#
# CSV 열:
#   t_ms        세션 시작 후 경과 시간 [ms]
#   event       cmd(명령 시작) / sample(주기 기록) / note
#   label       명령 이름 (예: fwd50, stop)
#   step, turn  현재 move() 인자 [mm], [deg]
#   gyro_z      z축 각속도 [deg/s] (yaw 축, 좌회전 +)
#   yaw_int     gyro_z 에서 bias 를 빼고 적분한 yaw [deg] (좌회전 +)
#   roll, pitch read_angle() 값
#   sonar_cm    초음파 거리 (cm 추정, 약 100ms 마다 갱신)
#   battery_mv  배터리 전압 [mV] (약 1s 마다 갱신)

import os
import time

import Hiwonder
import Hiwonder_IIC

LOG_DIR = "/logs"
SONAR_MAX_CM = 500   # 이보다 큰 초음파 값은 측정 실패로 처리
HEADER = "t_ms,event,label,step,turn,gyro_z,yaw_int,roll,pitch,sonar_cm,battery_mv\n"


class YawTracker:
    """gyro z 를 적분해서 yaw 를 계산한다 (QMI8658 은 yaw 를 직접 주지 않음)."""

    def __init__(self, imu):
        self.imu = imu
        self.bias = 0.0
        self.yaw = 0.0
        self.gz = 0.0
        self._t = time.ticks_ms()

    def calibrate(self, ms=2000):
        """로봇이 정지한 상태에서 호출. gyro z 의 평균(bias)을 구한다."""
        n = 0
        s = 0.0
        t_end = time.ticks_add(time.ticks_ms(), ms)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            s += self.imu.read_gyro_data()[2]
            n += 1
            time.sleep_ms(5)
        self.bias = s / n if n else 0.0
        self.reset()
        return self.bias

    def reset(self):
        self.yaw = 0.0
        self._t = time.ticks_ms()

    def update(self):
        gz = self.imu.read_gyro_data()[2]
        now = time.ticks_ms()
        self.yaw += (gz - self.bias) * time.ticks_diff(now, self._t) / 1000.0
        self._t = now
        self.gz = gz
        return self.yaw


def _free_kb(path="/"):
    st = os.statvfs(path)
    return st[0] * st[3] // 1024


def _ensure_dir(path):
    try:
        os.mkdir(path)
    except OSError:
        pass  # 이미 있음


def _unique_path(session):
    base = "%s/%s" % (LOG_DIR, session)
    path = base + ".csv"
    i = 1
    while True:
        try:
            os.stat(path)
        except OSError:
            return path
        path = "%s-%d.csv" % (base, i)
        i += 1


class Logger:
    def __init__(self, session, row_period_ms=50, sonar_period_ms=100,
                 battery_period_ms=1000, calibrate_ms=2000, use_sonar=True):
        _ensure_dir(LOG_DIR)
        free = _free_kb()
        if free < 100:
            print("WARNING: flash free %d KB. 오래된 로그를 지우세요 (mpremote rm)." % free)

        i2c = Hiwonder_IIC.IIC(1)
        # QMI8658(i2c) 를 직접 만들면 객체마다 스레드가 생겨 반복 실행 시 'can't create thread' 오류가 난다.
        # MPU() 는 펌웨어가 공유하는 QMI8658 하나를 재사용한다 (2026-11-07 확인).
        self.imu = Hiwonder_IIC.MPU()
        # False 이면 주기적 flush 를 하지 않는다. 움직이는 동안 flash 쓰기가 수 초 멈출 수 있음
        # (2026-11-09: flush 순간 3.3 s 정지 → 4 s 회전이 7.1 s 로 늘어남)
        self.autoflush = True
        self.tracker = YawTracker(self.imu)
        self.sonar = Hiwonder_IIC.I2CSonar(i2c) if use_sonar else None

        self.row_period_ms = row_period_ms
        self.sonar_period_ms = sonar_period_ms
        self.battery_period_ms = battery_period_ms

        self.label = "idle"
        self.step = 0
        self.turn = 0
        self.sonar_cm = None
        self.battery_mv = None
        self.rows = 0

        self.path = _unique_path(session)
        self.f = open(self.path, "w")
        self.f.write(HEADER)

        if calibrate_ms:
            bias = self.tracker.calibrate(calibrate_ms)
        else:
            bias = 0.0
        self.t0 = time.ticks_ms()
        self._t_row = self.t0
        self._t_sonar = time.ticks_add(self.t0, -sonar_period_ms)
        self._t_batt = time.ticks_add(self.t0, -battery_period_ms)
        self._read_slow(force=True)
        self.note("gyro_bias=%.5f free_kb=%d" % (bias, free))
        print("logging to", self.path, "(gyro bias %.4f)" % bias)

    # --- 내부 ---------------------------------------------------------------
    def _read_slow(self, force=False):
        now = time.ticks_ms()
        if self.sonar and (force or time.ticks_diff(now, self._t_sonar) >= self.sonar_period_ms):
            try:
                d = self.sonar.getDistance()
                # 측정 실패 시 6142.3 같은 비정상 값이 나옴 (2026-11-07 확인) → 빈 값으로 기록
                self.sonar_cm = d if 0 < d <= SONAR_MAX_CM else None
            except Exception:
                self.sonar_cm = None
            self._t_sonar = now
        if force or time.ticks_diff(now, self._t_batt) >= self.battery_period_ms:
            try:
                self.battery_mv = Hiwonder.Battery_power()
            except Exception:
                self.battery_mv = None
            self._t_batt = now

    def _write(self, event):
        now = time.ticks_ms()
        try:
            roll, pitch = self.imu.read_angle()[:2]
        except Exception:
            roll, pitch = None, None
        self.f.write("%d,%s,%s,%d,%d,%.4f,%.4f,%s,%s,%s,%s\n" % (
            time.ticks_diff(now, self.t0), event, self.label, self.step, self.turn,
            self.tracker.gz, self.tracker.yaw,
            "" if roll is None else "%.2f" % roll,
            "" if pitch is None else "%.2f" % pitch,
            "" if self.sonar_cm is None else self.sonar_cm,
            "" if self.battery_mv is None else self.battery_mv))
        self.rows += 1
        if self.autoflush and self.rows % 20 == 0:
            self.f.flush()

    # --- 공개 API ------------------------------------------------------------
    def poll(self):
        """자주(5~10ms 마다) 호출. yaw 적분은 매번, CSV 기록은 row_period_ms 마다."""
        self.tracker.update()
        self._read_slow()
        now = time.ticks_ms()
        if time.ticks_diff(now, self._t_row) >= self.row_period_ms:
            self._t_row = now
            self._write("sample")

    def wait(self, ms):
        """ms 동안 기록하면서 대기 (time.sleep 대신 사용)."""
        t_end = time.ticks_add(time.ticks_ms(), ms)
        while time.ticks_diff(t_end, time.ticks_ms()) > 0:
            self.poll()
            time.sleep_ms(5)

    def set_command(self, label, step=0, turn=0):
        """명령을 바꿀 때 호출. 그 시점이 cmd 행으로 기록된다."""
        self.label = label
        self.step = step
        self.turn = turn
        self.tracker.update()
        self._write("cmd")

    def note(self, text):
        saved = self.label
        self.label = text.replace(",", ";")
        self._write("note")
        self.label = saved

    @property
    def yaw(self):
        return self.tracker.yaw

    def close(self):
        self._read_slow(force=True)
        self._write("sample")
        self.f.flush()
        self.f.close()
        print("saved %s (%d rows)" % (self.path, self.rows))
        return self.path


def run_move(mechdog, log, step, turn, duration_ms, label=None, settle_ms=1000):
    """move(step, turn) 을 duration_ms 동안 실행하고 정지. 전 구간을 기록한다."""
    if label is None:
        label = "move_%d_%d" % (step, turn)
    try:
        log.set_command(label, step, turn)
        mechdog.move(step, turn)
        log.wait(duration_ms)
    finally:
        mechdog.move(0, 0)
        log.set_command("stop", 0, 0)
    log.wait(settle_ms)
