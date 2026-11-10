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
    # 정지 후 흔들림이 가라앉는 시간 (P0-2 Step 10: 약 0.5 s). 이 시간 뒤 completed 발행
    "settle_ms": 500,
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


def mqtt_connect():
    global client
    if not CFG["broker_host"]:
        raise RuntimeError("broker_host is empty in %s" % CONFIG_PATH)
    cid = "%s-ct-%d" % (RID, now() % 100000)
    client = MQTTClient(cid, CFG["broker_host"], port=CFG["broker_port"],
                        keepalive=CFG["mqtt_keepalive_s"])
    client.set_callback(on_message)
    client.connect()
    client.subscribe(T_CMD, qos=CFG["command_qos"])
    client.subscribe(T_HB, qos=0)
    client.subscribe(T_ESTOP, qos=1)
    print("mqtt: connected to %s:%d as %s" % (CFG["broker_host"], CFG["broker_port"], cid))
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
    print("run", cmd_id, kind, "step=%d turn=%d run_ms=%d%s" % (step, turn, run_ms, gap))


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
    if a.t_stop is None:
        if time.ticks_diff(t, a.t0) >= a.run_ms:
            stop_motion()
            a.t_stop = t
    elif time.ticks_diff(t, a.t_stop) >= CFG["settle_ms"]:
        end_active("completed")


def main():
    global client
    print("mqtt_robot v%s, robot_id=%s, config=%s" % (VERSION, RID, CFG_SRC))
    stop_motion()
    ble_off()
    wifi_connect()
    sync_clock()
    print("clock synced:", clock_synced, utc_iso())
    mqtt_connect()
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


try:
    main()
finally:
    try:
        dog.move(0, 0)
    except Exception:
        pass
