# gw_robot.py — robot-gateway 용 로봇 측 명령 처리기 (P0-2 Step 11, v0.1)
#
# PC(robot-gateway) 와 USB 시리얼로 한 줄 텍스트 명령을 주고받는다.
# 거리·각도(SI 단위)를 받아 보정표(/calibration.json)로 걷는 시간을 정하고,
# IMU yaw 로 방향을 유지하거나 목표 각도에서 멈춘다. 이동 중 flash 쓰기는 하지 않는다.
#
# 로봇에 올리기:
#   python -m mpremote connect COM5 resume cp ../config/calibration.json :calibration.json
#   python -m mpremote connect COM5 resume cp logger.py :logger.py      (YawTracker 사용)
#   python -m mpremote connect COM5 resume cp gw_robot.py :main.py
#   개발용으로 되돌리기: python -m mpremote connect COM5 cp main_dev.py :main.py
#   ※ 이 프로그램이 실행 중일 때는 'resume' 없이 연결해야 Ctrl-C 로 멈추고 파일을 올릴 수 있다.
#
# 프로토콜 (줄 단위, PC → 로봇):  <seq> <명령> [인자...]
#   <seq> ping
#   <seq> status
#   <seq> calib                       로봇이 정지한 상태에서 gyro 영점 재측정 (1 s)
#   <seq> stop
#   <seq> move <distance_m> [step=50|100] [hold=1|0]   + 전진, - 후진
#   <seq> turn <angle_rad>            + 좌회전(반시계)
#   <seq> exit                        프로그램 종료 → REPL (파일을 올릴 때: 그 뒤 mpremote resume cp ...)
#   <seq> set KEY=VALUE ...           조정값 변경 (CTRL_MS, HOLD_KP, HOLD_TMAX, HOLD_MIN_DT, TURN_LEAD_DEG, SAFETY_CM, TURN_CMD)
# 응답 (로봇 → PC):  @<seq> <상태> key=value ...
#   상태: ok, accepted, completed, failed, cancelled, superseded, rejected
#   '@' 로 시작하지 않는 줄(펌웨어 출력 등)은 PC 가 무시한다.
#
# 눈 LED: 파랑 = 대기, 초록 = 이동, 노랑 = 영점 측정, 빨강 = 안전 정지

import sys
import time
import math
import json
import select

import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

sys.modules.pop("logger", None)
from logger import YawTracker

# ---- 설정 -----------------------------------------------------------------------
LOOP_MS = 10
CTRL_MS = 300             # 방향 유지 명령 재전송 주기 (50 ms 로 바꿔 보내면 보드가 멈춤, 2026-11-10)
HOLD_MIN_DT = 2           # turn 값이 이만큼 이상 바뀔 때만 move() 재전송
SETTLE_MS = 500           # 정지 후 안정 대기 (Step 10: 약 0.5 s)
HOLD_KP = 2.0             # 방향 유지: turn = -KP * yaw 오차[deg]
HOLD_TMAX = 20            # 방향 유지 turn 최대값
TURN_CMD = 30             # 제자리 회전 turn 값
TURN_LEAD_DEG = 2.0       # 목표보다 이만큼 먼저 정지 명령 (정지 지연·관성)
SAFETY_CM = 15            # 전진 중 앞 장애물이 이보다 가까우면 안전 정지
SONAR_MS = 100
MIN_MOVE_MS = 300

DEFAULT_CAL = {
    "linear": {
        "fwd50": {"step": 50, "speed_cm_s": 9.1, "start_stop_loss_cm": 0.3},
        "fwd100": {"step": 100, "speed_cm_s": 15.6, "start_stop_loss_cm": 3.6},
        "back50": {"step": -50, "speed_cm_s": 6.8, "start_stop_loss_cm": 1.0},
        "back100": {"step": -100, "speed_cm_s": 12.2, "start_stop_loss_cm": 6.0},
    },
    "turn": {"left30": {"rate_deg_s": 11.0}, "right30": {"rate_deg_s": 10.1}},
}


def load_cal():
    try:
        with open("/calibration.json") as f:
            return json.load(f), "file"
    except Exception:
        return DEFAULT_CAL, "default"


# ---- 장치 -----------------------------------------------------------------------
sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))
imu = Hiwonder_IIC.MPU()
yaw = YawTracker(imu)
CAL, CAL_SRC = load_cal()


def led(r, g, b):
    try:
        sonar.setRGB(0, r, g, b)
    except Exception:
        pass


def battery():
    try:
        return Hiwonder.Battery_power()
    except Exception:
        return -1


def read_sonar():
    try:
        d = sonar.getDistance()
        return d if 0 < d <= 500 else None
    except Exception:
        return None


def reply(seq, status, **kv):
    parts = ["@%s %s" % (seq, status)]
    for k in kv:
        v = kv[k]
        if isinstance(v, float):
            v = "%.2f" % v
        parts.append("%s=%s" % (k, v))
    print(" ".join(parts))


# ---- 입력 -----------------------------------------------------------------------
_poll = select.poll()
_poll.register(sys.stdin, select.POLLIN)
_buf = ""


def read_lines():
    global _buf
    out = []
    while _poll.poll(0):
        ch = sys.stdin.read(1)
        if not ch:
            break
        if ch in "\r\n":
            if _buf.strip():
                out.append(_buf.strip())
            _buf = ""
        else:
            _buf += ch
            if len(_buf) > 200:
                _buf = ""
    return out


# ---- 동작 상태 ------------------------------------------------------------------
class Active:
    """실행 중 명령 하나."""
    def __init__(self, seq, kind):
        self.seq = seq
        self.kind = kind          # "move" / "turn"
        self.phase = "run"        # run → settle
        self.t0 = time.ticks_ms()
        self.t_stop = None
        self.y0 = yaw.yaw
        self.step = 0
        self.turn = 0
        self.hold = False
        self.t_end = None         # move: 정지 시각
        self.target = 0.0         # turn: 목표 각도 [deg]
        self.t_limit = None       # turn: 시간 제한
        self.result = "completed"
        self.err = None
        self.extra = {}


dog = None
act = None
t_ctrl = 0
t_sonar = 0
sonar_cm = None


def stop_motion():
    dog.move(0, 0)


def finish_run(reason="completed", err=None):
    """정지 명령을 보내고 settle 단계로."""
    global act
    stop_motion()
    act.t_stop = time.ticks_ms()
    act.phase = "settle"
    act.result = reason
    act.err = err


def report(a):
    dy = yaw.yaw - a.y0
    run_ms = time.ticks_diff(a.t_stop, a.t0) if a.t_stop else 0
    kv = {"kind": a.kind, "run_ms": run_ms, "yaw_deg": dy, "batt": battery()}
    kv.update(a.extra)
    if a.err:
        kv["error"] = a.err
    reply(a.seq, a.result, **kv)


def end_active(status=None, cut=False):
    """현재 명령을 끝내고 보고한다. status 를 주면 그 상태로 덮어쓴다 (cancelled/superseded)."""
    global act
    if act is None:
        return
    if act.phase == "run":            # 아직 움직이는 중에 끊긴 경우만 상태를 덮어쓴다
        stop_motion()
        act.t_stop = time.ticks_ms()
        if status:
            act.result = status
    elif cut:
        act.extra["settle_cut"] = 1   # 정지 후 안정 대기 중에 다음 명령이 옴
    report(act)
    act = None
    led(0, 0, 255)


def start_move(seq, args):
    global act
    dist = float(args[0])
    opts = dict(a.split("=") for a in args[1:] if "=" in a)
    if dist >= 0:
        key = "fwd%s" % opts.get("step", "100")
    else:
        key = "back%s" % opts.get("step", "50")
    lin = CAL["linear"].get(key)
    if lin is None:
        reply(seq, "rejected", error="invalid_parameters", msg="no_calibration_" + key)
        return
    d_cm = abs(dist) * 100.0
    v = lin["speed_cm_s"]
    loss = lin.get("start_stop_loss_cm", 0.0)
    ms = int(max(MIN_MOVE_MS, (d_cm - loss) / v * 1000.0))
    end_active("superseded", cut=True)
    a = Active(seq, "move")
    a.step = lin["step"]
    a.hold = opts.get("hold", "1" if dist >= 0 else "0") == "1"
    a.t_end = time.ticks_add(a.t0, ms)
    a.extra = {"key": key, "plan_ms": ms}
    act = a
    led(0, 255, 0)
    dog.move(a.step, 0)
    reply(seq, "accepted", kind="move", key=key, plan_ms=ms, hold=int(a.hold))


def start_turn(seq, args):
    global act
    ang = math.degrees(float(args[0]))
    if abs(ang) < 1.0:
        reply(seq, "completed", kind="turn", run_ms=0, yaw_deg=0.0, note="below_1deg")
        return
    rate = CAL["turn"]["left30" if ang > 0 else "right30"]["rate_deg_s"]
    end_active("superseded", cut=True)
    a = Active(seq, "turn")
    a.turn = TURN_CMD if ang > 0 else -TURN_CMD
    a.target = ang
    a.t_limit = time.ticks_add(a.t0, int(abs(ang) / rate * 1800 + 2000))
    a.extra = {"target_deg": ang}
    act = a
    led(0, 255, 0)
    dog.move(0, a.turn)
    reply(seq, "accepted", kind="turn", target_deg=ang)


def do_calib(seq):
    end_active("cancelled", cut=True)
    led(255, 160, 0)
    b = yaw.calibrate(1000)
    led(0, 0, 255)
    reply(seq, "completed", kind="calib", bias=b)


def handle(line):
    parts = line.split()
    if len(parts) < 2:
        return
    seq, cmd, args = parts[0], parts[1], parts[2:]
    try:
        if cmd == "ping":
            reply(seq, "ok", pong=1)
        elif cmd == "status":
            reply(seq, "ok", state=(act.kind + "/" + act.phase) if act else "idle",
                  yaw=yaw.yaw, bias=yaw.bias, batt=battery(),
                  sonar=sonar_cm if sonar_cm is not None else -1, cal=CAL_SRC)
        elif cmd == "stop":
            end_active("cancelled", cut=True)
            stop_motion()
            reply(seq, "completed", kind="stop")
        elif cmd == "move":
            start_move(seq, args)
        elif cmd == "turn":
            start_turn(seq, args)
        elif cmd == "calib":
            do_calib(seq)
        elif cmd == "exit":
            end_active("cancelled", cut=True)
            stop_motion()
            reply(seq, "ok", exit=1)
            raise SystemExit
        elif cmd == "set":
            g = globals()
            for kv in args:
                k, v = kv.split("=")
                if k not in ("CTRL_MS", "HOLD_KP", "HOLD_TMAX", "HOLD_MIN_DT", "TURN_LEAD_DEG", "SAFETY_CM", "TURN_CMD"):
                    raise ValueError("unknown_" + k)
                g[k] = float(v) if "." in v else int(v)
            reply(seq, "ok", CTRL_MS=CTRL_MS, HOLD_KP=HOLD_KP, HOLD_TMAX=HOLD_TMAX, HOLD_MIN_DT=HOLD_MIN_DT,
                  TURN_LEAD_DEG=TURN_LEAD_DEG, SAFETY_CM=SAFETY_CM, TURN_CMD=TURN_CMD)
        else:
            reply(seq, "rejected", error="unsupported_action", msg=cmd)
    except Exception as e:
        reply(seq, "rejected", error="invalid_parameters", msg=str(e).replace(" ", "_"))


def tick():
    global t_ctrl, t_sonar, sonar_cm
    now = time.ticks_ms()
    yaw.update()
    if time.ticks_diff(now, t_sonar) >= SONAR_MS:
        t_sonar = now
        sonar_cm = read_sonar()
    if act is None:
        return
    a = act
    if a.phase == "run":
        if a.kind == "move":
            if a.step > 0 and sonar_cm is not None and sonar_cm < SAFETY_CM:
                led(255, 0, 0)
                finish_run("failed", "safety_stop")
                return
            if time.ticks_diff(a.t_end, now) <= 0:
                finish_run()
                return
            if a.hold and time.ticks_diff(now, t_ctrl) >= CTRL_MS:
                t_ctrl = now
                err = yaw.yaw - a.y0
                t = int(max(-HOLD_TMAX, min(HOLD_TMAX, -HOLD_KP * err)))
                if abs(t - a.turn) >= HOLD_MIN_DT:
                    a.turn = t
                    a.extra["n_ctrl"] = a.extra.get("n_ctrl", 0) + 1
                    dog.move(a.step, t)
        else:  # turn
            done = (yaw.yaw - a.y0) * (1 if a.target > 0 else -1)
            if done >= abs(a.target) - TURN_LEAD_DEG:
                finish_run()
                return
            if time.ticks_diff(a.t_limit, now) <= 0:
                finish_run("failed", "timeout")
                return
    elif a.phase == "settle":
        if time.ticks_diff(now, a.t_stop) >= SETTLE_MS:
            end_active()


def main():
    global dog
    led(255, 160, 0)
    dog = MechDog()
    time.sleep(1)
    dog.set_default_pose()
    time.sleep(1.5)
    bias = yaw.calibrate(2000)       # 로봇을 가만히 둘 것
    led(0, 0, 255)
    reply(0, "ready", cal=CAL_SRC, bias=bias, batt=battery())
    try:
        while True:
            for line in read_lines():
                handle(line)
            tick()
            time.sleep_ms(LOOP_MS)
    except SystemExit:
        led(0, 0, 0)
        print("gw_robot exit")


main()
