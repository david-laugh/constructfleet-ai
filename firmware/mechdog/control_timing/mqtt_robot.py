# mqtt_robot.py — P0-3 인식-판단-제어 주기: 로봇 측 MQTT 명령 수신기 (v0.1, MicroPython)
#
# 로봇 1대가 와이파이로 MQTT 브로커에 붙어 RobotCommand(v1)를 받고, CommandResult(v1)로 답한다.
#   명령 수신 즉시  -> status "accepted" (= ack)  /  잘못된 명령 -> "rejected"
#   동작 끝 + 안정 대기(settle_ms) 후 -> "completed" (= done)
#   실행 중 새 명령이 오면 이전 명령 -> "superseded"
#   하트비트가 heartbeat_timeout_ms 동안 없으면 move(0,0) 정지 (실행 중이면 "failed")
#   all/emergency-stop 수신 -> 즉시 move(0,0) (실행 중이면 "cancelled")
#
# 토픽 (prefix 기본값 dogistics/v1/robots, interfaces.md 초안 형식):
#   구독  <prefix>/<robot_id>/command          RobotCommand
#   발행  <prefix>/<robot_id>/command/result   CommandResult
#   구독  <prefix>/all/heartbeat               PC 하트비트 (내용 무관)
#   구독  <prefix>/all/emergency-stop          전체 정지 (내용 무관)
#
# 설정: 로봇의 /ct_config.json  (ct_config.example.json 참고. 와이파이 정보가 들어가므로 커밋 금지)
# 로봇에 올리기·실행: 같은 폴더 README.md 참고.
#
# 지연 계산은 PC 시계로만 한다 (PC 기준 왕복 시간). 로봇 timestamp 는 참고용이다.
# 로봇은 ttl_ms 를 검사하지 않는다 (로봇 시계가 PC 와 맞는다는 보장이 없음).

import gc
import time
import json
import math

import network
from umqtt.simple import MQTTClient
from HW_MechDog import MechDog

VERSION = "0.1"
CONFIG_PATH = "/ct_config.json"

DEFAULTS = {
    "robot_id": "mechdog-01",
    "wifi_ssid": "",
    "wifi_password": "",
    "broker_host": "",
    # broker_host 에 못 붙으면 차례로 시도할 주소 (카메라 와이파이에서 PC 주소가 .2 가 아닐 때가 있음, 11-15)
    "broker_fallback_hosts": [],
    # 처음 접속 시도 횟수 (0 = 붙을 때까지 계속, 로봇은 가만히 있음)
    "mqtt_connect_attempts": 5,
    "mqtt_probe_timeout_s": 1.5,   # 주소마다 먼저 이 시간 안에 응답하는지 확인 (없는 주소에서 오래 막히지 않게)
    "broker_port": 1883,
    "topic_prefix": "dogistics/v1/robots",
    "command_qos": 1,
    # move(step, turn) 값 (P0-2 이성민 실측 조건과 동일하게 기본값 설정)
    "step_forward": 50,
    "step_backward": -50,
    "turn_left": 30,
    "turn_right": -30,
    # 거리·각도 -> 걷는 시간 변환용 속도 (P0-2 보정표 v0.1, firmware/mechdog/config/calibration.json)
    "speed_forward_cm_s": 9.1,
    "speed_backward_cm_s": 6.8,
    "rate_left_deg_s": 11.0,
    "rate_right_deg_s": 10.1,
    # 정상 범위 (밖이면 rejected)
    "max_distance_m": 1.0,
    "max_angle_deg": 180.0,
    "min_action_ms": 200,
    "max_action_ms": 10000,
    # run_preset_action 로 실행할 수 있는 내장 동작 (P0-2 SDK 분석 목록 중 운반에 쓸 만한 것)
    "presets": ["left_foot_kick", "right_foot_kick", "stand_four_legs"],
    "preset_max_ms": 6000,      # action_is_over() 가 끝을 알려주지 않을 때의 상한
    "preset_min_ms": 300,       # 시작 직후 action_is_over() 오판 방지
    # set_posture 허용 범위 (출고 main.py 의 제한: 높이 -25~+15 mm, 기울기 ±17°)
    "posture_height_range": [-25, 15],
    "posture_pitch_max": 17,
    # 정지 후 흔들림이 가라앉는 시간 (P0-2 Step 10: 약 0.5 s). 이 시간 뒤 completed 발행
    "settle_ms": 500,
    # 회전: "imu" = 자이로 z 적분으로 목표 각도에서 정지, "time" = 보정표 속도로 시간 계산
    "turn_mode": "imu",
    "motion_gyro_dps": 20.0,    # ④-3: 자이로 |x|+|y|+|z| 가 이 값 이상이면 움직이기 시작으로 봄 [deg/s]
    "turn_lead_deg": 2.0,       # 정지 지연·관성으로 더 도는 만큼 먼저 정지 (P0-2 Member 01 값)
    "gyro_bias_ms": 1000,       # 시작 시 정지 상태에서 자이로 영점 측정 시간
    "heartbeat_timeout_ms": 2000,
    "loop_sleep_ms": 5,
    "mqtt_keepalive_s": 30,
}


# ---- 설정 -----------------------------------------------------------------------
def load_config():
    cfg = dict(DEFAULTS)
    try:
        with open(CONFIG_PATH) as f:
            user = json.load(f)
        for k in user:
            cfg[k] = user[k]
        src = "file"
    except OSError:
        src = "default (no %s)" % CONFIG_PATH
    return cfg, src


CFG, CFG_SRC = load_config()
RID = CFG["robot_id"]
PREFIX = CFG["topic_prefix"]
T_CMD = "%s/%s/command" % (PREFIX, RID)
T_RES = "%s/%s/command/result" % (PREFIX, RID)
T_HB = "%s/all/heartbeat" % PREFIX
T_ESTOP = "%s/all/emergency-stop" % PREFIX

dog = MechDog()


# ---- 자이로 (yaw) ---------------------------------------------------------------
# P0-2 (Member 01) 확인: IMU = QMI8658, read_angle() 은 yaw 없음, read_gyro_data()[2] = z [deg/s], 좌회전 +.
# MechDog() 가 이미 IMU 를 쓰므로 새 QMI8658() 대신 공유 객체 Hiwonder_IIC.MPU() 를 쓴다.
imu = None
gyro_bias = 0.0


def gyro_z():
    return imu.read_gyro_data()[2] - gyro_bias


def gyro_init():
    """정지 상태에서 영점(bias) 측정. 실패하면 회전은 시간 방식으로."""
    global imu, gyro_bias
    try:
        import Hiwonder_IIC
        imu = Hiwonder_IIC.MPU()
        s, n, t0 = 0.0, 0, time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < CFG["gyro_bias_ms"]:
            s += imu.read_gyro_data()[2]
            n += 1
            time.sleep_ms(10)
        gyro_bias = s / n
        print("gyro: bias %.3f deg/s (%d samples)" % (gyro_bias, n))
    except Exception as e:
        imu = None
        print("gyro: unavailable (%s) -> turn_mode time" % e)


def now():
    return time.ticks_ms()


# ---- 시계 (참고용 timestamp) ------------------------------------------------------
clock_synced = False


def sync_clock():
    """NTP 로 로봇 시계를 맞춘다. 실패해도 동작에는 영향 없음 (timestamp_source=estimated)."""
    global clock_synced
    try:
        import ntptime
        ntptime.settime()
        clock_synced = True
    except Exception as e:
        print("ntp failed:", e)
        clock_synced = False


def utc_iso():
    t = time.gmtime()
    ms = time.ticks_ms() % 1000  # 밀리초는 근사값 (RTC 와 정렬되지 않음)
    return "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ" % (t[0], t[1], t[2], t[3], t[4], t[5], ms)


# ---- 와이파이 / MQTT --------------------------------------------------------------
wlan = None  # BLE 를 끈 뒤에 만든다 (BLE 가 켜진 채로 WLAN() 을 만들면 0x0101 오류, 2026-11-10 확인)


def ble_off():
    """출고 main.py(앱 제어)가 켠 BLE 를 끈다. BLE 가 켜진 채로는 메모리가 약 39 KB 뿐이라
    wlan.active(True) 가 'Wifi Unknown Error 0x0101'(메모리 부족) 또는 멈춤으로 실패했다 (2026-11-10 확인)."""
    try:
        import bluetooth
        ble = bluetooth.BLE()
        if ble.active():
            ble.active(False)
            print("ble: turned off for wifi")
    except Exception as e:
        print("ble off failed:", e)
    gc.collect()
    try:
        print("free mem:", gc.mem_free())
    except AttributeError:  # CPython 가짜 로봇 테스트
        pass


def wifi_connect():
    global wlan
    if wlan is None:
        wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if wlan.isconnected():
        return
    if not CFG["wifi_ssid"]:
        raise RuntimeError("wifi_ssid is empty in %s" % CONFIG_PATH)
    print("wifi: connecting to", CFG["wifi_ssid"])
    wlan.connect(CFG["wifi_ssid"], CFG["wifi_password"])
    t0 = now()
    while not wlan.isconnected():
        if time.ticks_diff(now(), t0) > 20000:
            raise RuntimeError("wifi connect timeout (20 s)")
        time.sleep_ms(200)
    print("wifi: connected, IP =", wlan.ifconfig()[0])


client = None


broker_host = None     # 실제로 붙은 주소 (재접속 때 먼저 씀)


def mqtt_connect():
    global client, broker_host
    if not CFG["broker_host"]:
        raise RuntimeError("broker_host is empty in %s" % CONFIG_PATH)
    hosts = [CFG["broker_host"]] + [h for h in CFG["broker_fallback_hosts"] if h != CFG["broker_host"]]
    if broker_host in hosts:
        hosts.remove(broker_host)
        hosts.insert(0, broker_host)
    err = None
    for h in hosts:
        try:
            _mqtt_connect_to(h)
            broker_host = h
            return
        except OSError as e:
            err = e
            print("mqtt: %s failed: %s" % (h, e))
    raise err


def _probe(host):
    """브로커 주소가 1.5 s 안에 응답하는지 먼저 본다. 로봇의 umqtt.simple 은 connect(timeout=) 를 지원하지 않아
    없는 주소에 붙으면 오래 막혀(11-15: 4 분 넘게) 다른 주소도 못 시도하고 USB 명령도 안 받았다."""
    # settimeout 은 이 펌웨어에서 connect 에 안 먹힘 (없는 주소 60 s 막힘, 11-15 실측) → 논블로킹 connect + poll
    import socket
    import select
    if wlan is not None and host == wlan.ifconfig()[0]:
        raise OSError(113)     # 자기 자신 주소 (로봇이 .2 를 먼저 받을 때가 있음)
    addr = socket.getaddrinfo(host, CFG["broker_port"])[0][-1]
    s = socket.socket()
    try:
        s.setblocking(False)
        try:
            s.connect(addr)
        except OSError as e:
            if e.args[0] not in (115, 119, 11):     # EINPROGRESS / EAGAIN 이면 진행 중
                raise
        p = select.poll()
        p.register(s, select.POLLOUT | select.POLLERR | select.POLLHUP)
        ev = p.poll(int(CFG["mqtt_probe_timeout_s"] * 1000))
        if not ev or ev[0][1] & (select.POLLERR | select.POLLHUP):
            raise OSError(110)
    finally:
        s.close()


def _mqtt_connect_to(host):
    global client
    _probe(host)
    cid = "%s-ct-%d" % (RID, now() % 100000)
    client = MQTTClient(cid, host, port=CFG["broker_port"],
                        keepalive=CFG["mqtt_keepalive_s"])
    client.set_callback(on_message)
    client.connect()
    client.subscribe(T_CMD, qos=CFG["command_qos"])
    client.subscribe(T_HB, qos=0)
    client.subscribe(T_ESTOP, qos=1)
    print("mqtt: connected to %s:%d as %s" % (host, CFG["broker_port"], cid))
    print("mqtt: listening on", T_CMD)


def publish_result(cmd_id, status, code=None, message="", trace_id=None):
    msg = {
        "schema_version": "command-result.v1",
        "command_id": cmd_id,
        "robot_id": RID,
        "status": status,
        "timestamp": utc_iso(),
        "timestamp_source": "robot_reported" if clock_synced else "estimated",
        "error": None if code is None else {"code": code, "message": message},
        "trace_id": trace_id,
    }
    # QoS 0: umqtt.simple 의 QoS 1 publish 는 PUBACK 을 기다리며 블로킹되어 제어 루프를 막는다
    client.publish(T_RES, json.dumps(msg), False, 0)


# ---- 동작 상태 --------------------------------------------------------------------
class Active:
    def __init__(self, cmd_id, trace_id, kind, run_ms):
        self.cmd_id = cmd_id
        self.trace_id = trace_id
        self.kind = kind
        self.run_ms = run_ms
        self.t0 = now()
        self.t_stop = None  # 정지 명령을 보낸 시각 (이후 settle 대기)
        self.target_deg = None   # imu 회전: 목표 |각도|
        self.yaw = 0.0           # imu 회전: 누적 yaw [deg]
        self.yaw_at_stop = None
        self.t_gyro = self.t0
        self.t_motion = None     # 몸이 실제로 움직이기 시작한 시각 (자이로, ④-3)


active = None
last_hb = None          # 마지막 하트비트 수신 시각 (None = 아직 한 번도 못 받음)
hb_lost = False
last_seq = -1
recent_ids = []         # QoS 1 재전달 중복 무시용


last_stop = None        # 마지막으로 move(0,0) 한 시각 (끊김 시간 기록용)


def stop_motion():
    global last_stop
    dog.move(0, 0)
    last_stop = now()


def end_active(status, code=None, message=""):
    """실행 중 명령을 status 로 끝낸다 (completed 는 tick 에서 처리)."""
    global active
    if active is None:
        return
    a = active
    active = None
    publish_result(a.cmd_id, status, code, message, a.trace_id)


def plan(action, p):
    """(kind, step, turn, run_ms) 또는 예외(ValueError: 범위 밖)."""
    if action == "move":
        d = p.get("distance_m")
        if not isinstance(d, (int, float)) or d == 0:
            raise ValueError("distance_m must be a non-zero number")
        if abs(d) > CFG["max_distance_m"]:
            raise ValueError("|distance_m| > max_distance_m (%s)" % CFG["max_distance_m"])
        if d > 0:
            step, speed, kind = CFG["step_forward"], CFG["speed_forward_cm_s"], "forward"
        else:
            step, speed, kind = CFG["step_backward"], CFG["speed_backward_cm_s"], "backward"
        run_ms = int(abs(d) * 100.0 / speed * 1000)
        turn = 0
    elif action == "turn":
        a = p.get("angle_rad")
        if not isinstance(a, (int, float)) or a == 0:
            raise ValueError("angle_rad must be a non-zero number")
        deg = abs(a) * 180.0 / math.pi
        if deg > CFG["max_angle_deg"]:
            raise ValueError("|angle| > max_angle_deg (%s)" % CFG["max_angle_deg"])
        if a > 0:
            turn, rate, kind = CFG["turn_left"], CFG["rate_left_deg_s"], "left"
        else:
            turn, rate, kind = CFG["turn_right"], CFG["rate_right_deg_s"], "right"
        run_ms = int(deg / rate * 1000)
        step = 0
    else:
        raise ValueError("unsupported")
    if run_ms > CFG["max_action_ms"]:
        raise ValueError("run_ms %d > max_action_ms %d" % (run_ms, CFG["max_action_ms"]))
    return kind, step, turn, max(run_ms, CFG["min_action_ms"])


def handle_command(raw):
    global active, last_seq
    try:
        cmd = json.loads(raw)
    except Exception:
        print("bad json:", raw[:80])
        return
    cmd_id = cmd.get("command_id")
    trace_id = cmd.get("trace_id")
    if not cmd_id:
        print("no command_id, ignored")
        return
    if cmd.get("robot_id") != RID:
        print("robot_id mismatch, ignored:", cmd.get("robot_id"))
        return
    if cmd_id in recent_ids:
        print("duplicate", cmd_id, "ignored")
        return
    recent_ids.append(cmd_id)
    if len(recent_ids) > 20:
        recent_ids.pop(0)

    action = cmd.get("action")
    p = cmd.get("parameters") or {}

    if cmd.get("schema_version") != "robot-command.v1":
        publish_result(cmd_id, "rejected", "invalid_parameters",
                       "schema_version must be robot-command.v1", trace_id)
        return

    seq = cmd.get("sequence")
    if isinstance(seq, int):
        if seq <= last_seq:
            publish_result(cmd_id, "rejected", "invalid_parameters",
                           "stale sequence %d <= %d" % (seq, last_seq), trace_id)
            return
        last_seq = seq

    if action in ("stop", "emergency_stop"):
        was_moving = active is not None and active.t_stop is None
        stop_motion()
        publish_result(cmd_id, "accepted", trace_id=trace_id)
        if active is not None:
            if action == "emergency_stop":
                end_active("cancelled", "safety_stop", "emergency_stop")
            elif was_moving:
                end_active("superseded")      # 걷는 중에 stop 으로 끊음
            else:
                end_active("completed")       # 이미 멈춰 안정 대기 중이었음
        publish_result(cmd_id, "completed", trace_id=trace_id)
        return

    if action == "set_posture":
        # parameters: height_mm (음수 = 몸 낮춤), pitch_deg, duration_ms. 둘 다 0 이면 기본 자세.
        # set_pose 는 절대값 (2026-11-10 실기: 기본 자세에서 transform([0,0,-25]) 과 같은 서보 값)
        h = p.get("height_mm", 0)
        pit = p.get("pitch_deg", 0)
        ms = int(p.get("duration_ms", 800))
        lo, hi = CFG["posture_height_range"]
        if not isinstance(h, (int, float)) or not isinstance(pit, (int, float)) \
                or not (lo <= h <= hi) or abs(pit) > CFG["posture_pitch_max"]:
            publish_result(cmd_id, "rejected", "invalid_parameters",
                           "height_mm in [%s,%s], |pitch_deg| <= %s" % (lo, hi, CFG["posture_pitch_max"]), trace_id)
            return
        publish_result(cmd_id, "accepted", trace_id=trace_id)
        if active is not None:
            end_active("superseded" if active.t_stop is None else "completed")
            stop_motion()
        try:
            if h == 0 and pit == 0:
                dog.set_default_pose(duration=ms)
            else:
                dog.set_pose([0, 0, h], [0, pit, 0], ms)
        except Exception as e:
            publish_result(cmd_id, "failed", "sdk_error", "posture: %s" % e, trace_id)
            return
        active = Active(cmd_id, trace_id, "posture", ms)
        print("run", cmd_id, "posture height=%s pitch=%s" % (h, pit))
        return

    if action == "run_preset_action":
        name = p.get("preset_name")
        if name not in CFG["presets"]:
            publish_result(cmd_id, "rejected", "invalid_parameters",
                           "preset_name must be one of %s" % CFG["presets"], trace_id)
            return
        if last_hb is None or hb_lost:
            publish_result(cmd_id, "rejected", "safety_stop", "no PC heartbeat", trace_id)
            return
        publish_result(cmd_id, "accepted", trace_id=trace_id)
        if active is not None:
            end_active("superseded" if active.t_stop is None else "completed")
            stop_motion()
        try:
            dog.action_run(name)
        except Exception as e:
            publish_result(cmd_id, "failed", "sdk_error", "action_run: %s" % e, trace_id)
            return
        active = Active(cmd_id, trace_id, "preset", CFG["preset_max_ms"])
        print("run", cmd_id, "preset", name)
        return

    if action not in ("move", "turn"):
        publish_result(cmd_id, "rejected", "unsupported_action",
                       "action %s not supported" % action, trace_id)
        return

    if last_hb is None or hb_lost:
        publish_result(cmd_id, "rejected", "safety_stop", "no PC heartbeat", trace_id)
        return

    try:
        kind, step, turn, run_ms = plan(action, p)
    except ValueError as e:
        publish_result(cmd_id, "rejected", "invalid_parameters", str(e), trace_id)
        return

    publish_result(cmd_id, "accepted", trace_id=trace_id)   # ack: 동작 시작 전에 보낸다
    t = now()
    gap = ""
    if active is not None and active.t_stop is None:
        # 아직 걷는 중에 다음 명령이 옴 -> 멈추지 않고 이어서 동작 (끊김 없음)
        end_active("superseded")
    else:
        if active is not None:
            # 이미 멈춰서 안정 대기 중이었음 -> 이전 명령은 끝난 것 (끊김 있음)
            end_active("completed")
        if last_stop is not None:
            gap = " gap_ms=%d" % time.ticks_diff(t, last_stop)   # 멈춰 있던 시간 (USB 로그용)
    dog.move(step, turn)
    active = Active(cmd_id, trace_id, kind, run_ms)
    if action == "turn" and imu is not None and CFG["turn_mode"] == "imu":
        active.target_deg = abs(p["angle_rad"]) * 180.0 / math.pi
        active.run_ms = run_ms * 2 + 1000      # 자이로 방식의 안전 상한 (시간 계산값의 2배 + 1 s)
    print("run", cmd_id, kind, "step=%d turn=%d run_ms=%d%s%s" % (
        step, turn, run_ms, gap,
        "" if active.target_deg is None else " imu_target=%.1f" % active.target_deg))


def on_message(topic, msg):
    global last_hb, hb_lost
    t = topic.decode() if isinstance(topic, bytes) else topic
    if t == T_HB:
        last_hb = now()
        if hb_lost:
            print("heartbeat: back")
        hb_lost = False
    elif t == T_ESTOP:
        stop_motion()
        end_active("cancelled", "safety_stop", "all/emergency-stop")
        print("EMERGENCY STOP")
    elif t == T_CMD:
        handle_command(msg)


def tick():
    """주기 처리: 동작 시간 종료, settle 후 completed, 하트비트 감시."""
    global hb_lost
    t = now()
    if last_hb is not None and not hb_lost and time.ticks_diff(t, last_hb) > CFG["heartbeat_timeout_ms"]:
        hb_lost = True
        stop_motion()
        print("heartbeat: lost -> stop")
        end_active("failed", "robot_unreachable", "PC heartbeat lost")
        return
    a = active
    if a is None:
        return
    if a.t_motion is None and a.t_stop is None and imu is not None and a.kind not in ("preset", "posture"):
        # ④-3: 자이로 세 축 합이 기준을 넘으면 "실제로 움직이기 시작" → executing 보고
        try:
            g = imu.read_gyro_data()
            if abs(g[0]) + abs(g[1]) + abs(g[2] - gyro_bias) >= CFG["motion_gyro_dps"]:
                a.t_motion = t
                publish_result(a.cmd_id, "executing", trace_id=a.trace_id)
                print("motion start %s after %d ms" % (a.cmd_id, time.ticks_diff(t, a.t0)))
        except Exception:
            pass
    if a.t_stop is None:
        if a.kind == "preset":
            # 내장 동작: action_is_over() 가 True 가 되면 끝 (미검증 API → preset_max_ms 상한)
            el = time.ticks_diff(t, a.t0)
            over = False
            if el >= CFG["preset_min_ms"]:
                try:
                    over = bool(dog.action_is_over())
                except Exception:
                    over = False
            if over or el >= a.run_ms:
                print("preset done after %d ms (%s)" % (el, "action_is_over" if over else "max"))
                a.t_stop = t   # 내장 동작은 스스로 끝나므로 move(0,0) 하지 않음
        elif a.kind == "posture":
            if time.ticks_diff(t, a.t0) >= a.run_ms:
                a.t_stop = t   # 자세 변경은 move(0,0) 하지 않음 (자세 유지)
        elif a.target_deg is not None:
            integrate_yaw(a, t)
            if abs(a.yaw) >= a.target_deg - CFG["turn_lead_deg"] or time.ticks_diff(t, a.t0) >= a.run_ms:
                stop_motion()
                a.t_stop = t
                a.yaw_at_stop = a.yaw
        elif time.ticks_diff(t, a.t0) >= a.run_ms:
            stop_motion()
            a.t_stop = t
    else:
        if a.target_deg is not None:
            integrate_yaw(a, t)     # 정지 후 흔들림으로 더 돈 각도까지 잰다
        if time.ticks_diff(t, a.t_stop) >= CFG["settle_ms"]:
            if a.target_deg is not None:
                print("turn %s target=%.1f yaw_at_stop=%.1f yaw_final=%.1f time_ms=%d" % (
                    a.cmd_id, a.target_deg, a.yaw_at_stop, a.yaw, time.ticks_diff(a.t_stop, a.t0)))
            end_active("completed")


def integrate_yaw(a, t):
    dt = time.ticks_diff(t, a.t_gyro)
    a.t_gyro = t
    try:
        a.yaw += gyro_z() * dt / 1000.0
    except Exception:
        pass


def main():
    global client
    print("mqtt_robot v%s, robot_id=%s, config=%s" % (VERSION, RID, CFG_SRC))
    stop_motion()
    time.sleep_ms(500)      # 정지 자세가 가라앉은 뒤 자이로 영점
    gyro_init()
    ble_off()
    wifi_connect()
    sync_clock()
    print("clock synced:", clock_synced, utc_iso())
    # 처음 접속이 일시적으로 끊길 수 있다 (2026-11-11 실기: subscribe 중 ECONNABORTED) -> 몇 번 재시도
    # mqtt_connect_attempts = 0 이면 PC(브로커)가 나타날 때까지 가만히 기다리며 계속 시도 (케이블 없이 켜 둘 때)
    n_try = CFG["mqtt_connect_attempts"]
    attempt = 0
    while True:
        attempt += 1
        try:
            mqtt_connect()
            break
        except OSError as e:
            print("mqtt connect failed (%d/%s): %s" % (attempt, n_try or "inf", e))
            if n_try and attempt >= n_try:
                raise
            time.sleep_ms(2000)
            if not wlan.isconnected():
                try:
                    wifi_connect()
                except Exception as e2:
                    print("wifi retry failed:", e2)
    last_ping = now()
    while True:
        try:
            for _ in range(5):
                client.check_msg()
            tick()
            if time.ticks_diff(now(), last_ping) > CFG["mqtt_keepalive_s"] * 500:
                client.ping()
                last_ping = now()
        except OSError as e:
            # 브로커·와이파이 끊김: 먼저 멈추고 재접속
            stop_motion()
            print("connection error:", e, "-> stop, reconnect in 2 s")
            globals()["active"] = None
            time.sleep_ms(2000)
            try:
                wifi_connect()
                mqtt_connect()
                last_ping = now()
            except Exception as e2:
                print("reconnect failed:", e2)
        time.sleep_ms(CFG["loop_sleep_ms"])


def log_file(msg):
    # 케이블 없이 켤 때는 화면이 없으므로 마지막 오류를 파일에 남긴다 (USB 연결 후 :ct_log.txt 로 확인)
    try:
        with open("ct_log.txt", "a") as f:
            f.write("%d %s\n" % (now(), msg))
    except Exception:
        pass


def run_forever():
    """main_run.py 용: 어떤 오류가 나도 재부팅 없이(일어섰다 앉지 않게) 5 s 뒤 처음부터 다시."""
    try:
        open("ct_log.txt", "w").close()
    except Exception:
        pass
    while True:
        try:
            main()
        except KeyboardInterrupt:
            raise
        except Exception as e:
            print("mqtt_robot error:", e, "-> retry in 5 s")
            log_file("error: %r" % (e,))
        try:
            dog.move(0, 0)
        except Exception:
            pass
        time.sleep_ms(5000)


if __name__ == "__main__":
    try:
        main()
    finally:
        try:
            dog.move(0, 0)
        except Exception:
            pass
