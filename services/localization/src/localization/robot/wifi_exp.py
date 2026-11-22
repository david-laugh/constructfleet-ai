"""MechDog 와이파이 장애 실험 자동 실행 (로봇은 움직이지 않음: PING/관찰만). Member 03, 2026-11-22.

    cd services/localization/src
    python -X utf8 -m localization.robot.wifi_exp --host <PC 의 LAN IP> --cond idle2 \
        --phases idle:300,ping5:60,ping1:300 [--read-log]

준비: 로봇 main.py = dg_main.py (USB 연결), 인증 브로커가 --host:--broker-port 에서 실행 중,
      data/secrets/wifi.json, mqtt.json (git 제외). 결과 보고서: docs/reports/member-03/2026-11-22-bridge-wifi-cause-isolation.md

조건 (같은 브리지 코드, setup 때 설정값만 다름):
    control : 0.4.0 과 같은 센서 주기 (idle_slow=False, 상태 메시지 200 ms)
    idle1   : 가만히 있을 때 자이로·기울기 1 Hz, 초음파 4 Hz, 상태 메시지 200 ms
    idle2   : 가만히 있을 때 자이로·기울기 2.5 Hz, 초음파 3 Hz, 상태 메시지 400 ms  (기본값)
    idle2_t2: idle2 + 소켓 제한 시간 0.4 s -> 2.0 s (로봇이 가만히 있을 때만. 걷는 시험에 쓰지 않음)
단계: idle:<초> = 명령 없이 관찰, pingN:<초> = 초당 N 번 PING
각 단계는 연결이 끊기면(텔레메트리 3초 없음) 거기서 멈춘다. 결과: data/wifi_exp/wifi_exp_<시각>_<cond>.json (git 제외)
로봇 기록(--read-log)은 USB 가 꽂혀 있어야 하고, 브리지를 Ctrl-C 로 멈춘 뒤 읽는다.
비밀번호는 출력·기록하지 않는다.
"""
import argparse
import json
import os
import secrets as pysecrets
import time
from pathlib import Path

OUT_DIR = Path(__file__).resolve().parents[5] / "data" / "wifi_exp"  # repo/data (git-ignored)

COND = {
    "control": {"idle_slow": False, "tel_ms": 200},
    "idle1": {"idle_slow": True, "idle_imu_ms": 1000, "idle_sonar_ms": 250, "tel_ms": 200},
    "idle2": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400},
    # robot must stay still: longer socket timeout (short Wi-Fi stalls no longer drop the link)
    "idle2_t2": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "sock_timeout_s": 2.0},
    # cause isolation (one switch each, on top of idle2):
    "notel": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 0},  # no periodic telemetry
    "noimu": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400},  # needs /dg_noimu at boot
    "tel1hz": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 1000},  # fix candidate A
    # fix candidate: stream off, PC asks for telemetry at 2.5 Hz (TELEMETRY command) -> robot only answers
    "telreq": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 0, "_req_hz": 2.5},
    # driver calls inside telemetry, one off each (stream as idle2: 400 ms)
    "nobat": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "tel_bat": False},
    "noidf": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "tel_idf": False},
    "norssi": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "tel_rssi": False},
    # fix candidate: back-pressure, telemetry pauses while the ESP-IDF heap is below 30 KB
    "txguard": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "tx_guard_kb": 30,
                "_probe": True},
    "pmdef": {"idle_slow": True, "idle_imu_ms": 400, "idle_sonar_ms": 333, "tel_ms": 400, "pm_none": False},
}
NEED_NOIMU = {"noimu"}


def setup(port, host, bport, robot_id, cfg, cond_name=""):
    """bridge.mqtt_setup() 과 같은 절차 + dgmqtt.run(**cfg) 로 실험 설정 전달."""
    from localization.robot.bridge import WIFI_CRED_FILE, BridgeError, MechDogBridge, local_version
    from localization.robot.mqtt_link import SESSION_FILE, load_mqtt_secrets
    from localization.scan.mechdog_serial import RawRepl

    b = MechDogBridge(port, robot_id)
    b.repl = RawRepl(port, timeout=5.0)
    cred = json.loads(WIFI_CRED_FILE.read_text(encoding="utf-8"))
    robot = load_mqtt_secrets()["robot"]
    if b._ev("'dgbridge' in __import__('sys').modules and __import__('dgbridge')._running"):
        raise BridgeError("bridge already running on the robot; power-cycle it first")
    up = b.upload(("dgbridge", "dgmqtt"))
    noimu_now = b._ev("globals().get('_dg_imu') is None")
    if cond_name in NEED_NOIMU and not noimu_now:
        raise BridgeError("noimu: IMU thread is running (create /dg_noimu, then power-cycle)")
    if cond_name not in NEED_NOIMU and noimu_now:
        raise BridgeError("IMU missing: remove /dg_noimu (or IMU init failed), then power-cycle")
    if not b._ev("globals().get('mechdog') is not None"):
        raise BridgeError("mechdog object missing (battery off?)")
    bat = b._ev("__import__('Hiwonder').Battery_power()")
    heap = b.heap()
    session = pysecrets.token_hex(6)
    extra = "".join(", %s=%r" % (k, v) for k, v in cfg.items())
    code = ("import dgmqtt, Hiwonder\n"
            f"dgmqtt.run({cred['ssid']!r}, {cred['password']!r}, {host!r}, {int(bport)}, {robot['user']!r}, "
            f"{robot['password']!r}, {robot_id!r}, {session!r}, dog=mechdog, sonar=i2csonar, "
            f"imu=globals().get('_dg_imu'), battery=Hiwonder.Battery_power{extra})\n")
    line = b._launch(code, b"DGMQTT READY", 60.0)
    _, _, ip, boot = line.split()
    sess = {"host": host, "port": int(bport), "robot_id": robot_id, "session_id": session, "robot_ip": ip,
            "boot_id": boot, "created": time.strftime("%Y-%m-%dT%H:%M:%S"), "bridge_version": local_version()}
    SESSION_FILE.parent.mkdir(parents=True, exist_ok=True)
    SESSION_FILE.write_text(json.dumps(sess, indent=2), encoding="utf-8")
    try:
        b.repl.s.close()
    except Exception:
        pass
    return {"robot_ip": ip, "boot_id": boot, "battery_mv_at_setup": bat, "upload": up,
            "idf_before_launch": heap.get("idf"), "cfg": cfg, "imu_thread": not noimu_now}


NOTEL = False  # set in main(): tel_ms == 0 -> liveness from PING replies (the robot sends nothing else)
_last_pong = [0.0]


def _ping(link):
    n = len(link.rtt_ms)
    try:
        link.ping()
    except Exception:
        link.lost += 1
    if len(link.rtt_ms) > n:
        _last_pong[0] = time.monotonic()


PROBE = False  # telemetry may pause on purpose: alive = fresh telemetry OR a PING answered


def alive(link, timeout_s=3.0):
    if PROBE:
        if time.monotonic() - link.tel_rx < timeout_s or time.monotonic() - _last_pong[0] < timeout_s:
            return True
        _ping(link)
        return time.monotonic() - _last_pong[0] < timeout_s
    if NOTEL:
        if time.monotonic() - _last_pong[0] < timeout_s:
            return True
        _ping(link)  # one probe
        return time.monotonic() - _last_pong[0] < timeout_s
    try:
        link.wait_telemetry(timeout_s)
        return True
    except Exception:
        return False


def phase(link, kind, secs):
    t0 = time.monotonic()
    n0, l0 = len(link.rtt_ms), link.lost
    dropped_at = None
    period = None if kind == "idle" else 1.0 / float(kind[4:])
    while time.monotonic() - t0 < secs:
        ts = time.monotonic()
        if period is None:
            time.sleep(2.0 if NOTEL else 1.0)  # notel: alive() probes with a PING about every 2-3 s
        else:
            _ping(link)
            time.sleep(max(0.0, period - (time.monotonic() - ts)))
        if not alive(link, 3.0):
            dropped_at = round(time.monotonic() - t0, 1)
            break
    rtt = link.rtt_ms[n0:]
    from localization.robot.mqtt_link import _q
    return {"kind": kind, "planned_s": secs, "ran_s": round(time.monotonic() - t0, 1), "dropped_at_s": dropped_at,
            "ping": None if period is None else {"replies": len(rtt), "lost": link.lost - l0, "p50": _q(rtt, 0.5),
                                                  "p95": _q(rtt, 0.95), "max": max(rtt) if rtt else None},
            "telemetry": link.telemetry_stats(since=t0)}


def read_log(port, robot_id):
    from localization.robot.bridge import MechDogBridge
    from localization.scan.mechdog_serial import RawRepl
    import serial
    s = serial.Serial()  # DTR/RTS low before open, or the ESP32 resets and the RAM log is lost
    s.port, s.baudrate, s.timeout = port, 115200, 0.5
    s.dtr = False
    s.rts = False
    s.open()
    s.write(b"\r\x03\x03")  # Ctrl-C: stop the bridge (it is the REPL thread)
    time.sleep(1.0)
    s.read(65536)
    s.close()
    b = MechDogBridge(port, robot_id)
    b.repl = RawRepl(port, timeout=5.0)
    return b.read_log()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cond", choices=list(COND), default="idle2")
    ap.add_argument("--phases", default="idle:300,ping5:60,ping1:300")
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--host", default=os.environ.get("MQTT_LAN_BIND"), required="MQTT_LAN_BIND" not in os.environ,
                    help="PC LAN IP the broker listens on (robot connects here)")
    ap.add_argument("--broker-port", type=int, default=1884)
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("--skip-setup", action="store_true", help="bridge already running (use mqtt_session.json)")
    ap.add_argument("--read-log", action="store_true")
    a = ap.parse_args()
    os.environ["MQTT_LAN_BIND"], os.environ["MQTT_LAN_PORT"] = a.host, str(a.broker_port)
    rep = {"cond": a.cond, "start": time.strftime("%Y-%m-%dT%H:%M:%S"), "phases": []}
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / ("wifi_exp_%s_%s.json" % (time.strftime("%Y%m%dT%H%M%S"), a.cond))

    def save():
        out.write_text(json.dumps(rep, indent=1, ensure_ascii=False), encoding="utf-8")

    if not a.skip_setup:
        print("setup", a.cond, COND[a.cond], flush=True)
        rep["setup"] = setup(a.port, a.host, a.broker_port, a.robot_id,
                             {k: v for k, v in COND[a.cond].items() if not k.startswith("_")}, a.cond)
        print("  ok", rep["setup"]["robot_ip"], rep["setup"]["boot_id"], "bat", rep["setup"]["battery_mv_at_setup"],
              flush=True)
        save()
    from localization.robot.mqtt_link import MechDogMqttLink
    link = MechDogMqttLink(host=a.host, robot_id=a.robot_id)
    global NOTEL, PROBE
    PROBE = bool(COND[a.cond].get("_probe"))
    req_hz = COND[a.cond].get("_req_hz")
    NOTEL = COND[a.cond].get("tel_ms") == 0 and not req_hz
    if PROBE:
        try:
            link.wait_telemetry(8.0)  # first real telemetry: boot_id for commands
        except Exception:
            pass
        link.wait_telemetry = lambda timeout_s=0: link.tel or {}  # PINGs must not wait for paused telemetry
        rep["note"] = "tx_guard: telemetry may pause; liveness = telemetry or PING within 3 s"
    if req_hz:
        import threading
        from localization.robot.mqtt_link import SESSION_FILE
        link.tel = {"boot_id": json.loads(SESSION_FILE.read_text(encoding="utf-8"))["boot_id"], "t_ms": 0}
        rep["note"] = "telemetry on request: TELEMETRY command at %.1f Hz (QoS 0), robot stream off" % req_hz

        def _req():
            while True:
                try:
                    link._send("TELEMETRY", qos=0)
                except Exception:
                    pass
                time.sleep(1.0 / req_hz)
        threading.Thread(target=_req, daemon=True).start()
    if NOTEL:
        link.wait_telemetry = lambda timeout_s=0: {}  # ping()/request_status() wait for telemetry first
        # without telemetry the PC link knows no boot_id (robot rejects every command as "session") and its
        # HEARTBEAT loop stays silent (it only beats while telemetry is fresh). Feed both so the robot sees the
        # same incoming traffic as in idle2: 5 Hz HEARTBEAT + PINGs. t_ms only matters for motion (none here).
        import threading
        from localization.robot.mqtt_link import SESSION_FILE
        boot = json.loads(SESSION_FILE.read_text(encoding="utf-8"))["boot_id"]
        link.tel = {"boot_id": boot, "t_ms": 0}

        def _fresh():
            while True:
                link.tel_rx = time.monotonic()
                time.sleep(0.5)
        threading.Thread(target=_fresh, daemon=True).start()
        rep["note"] = "tel_ms=0: liveness by PING (idle ~0.4 Hz PING), PC HEARTBEAT 5 Hz forced on, boot_id from session file"
    if not alive(link, 8.0):
        rep["error"] = "no telemetry after setup"
    else:
        for spec in a.phases.split(","):
            kind, secs = spec.split(":")
            print("phase", kind, secs, "s", flush=True)
            r = phase(link, kind, float(secs))
            rep["phases"].append(r)
            t = r["telemetry"]
            print("  ran %ss dropped_at=%s ping=%s idf=%s gaps>1s=%s" % (
                r["ran_s"], r["dropped_at_s"], r["ping"], t.get("idf_free"), t.get("gaps_over_1s")), flush=True)
            save()
            if r["dropped_at_s"] is not None:
                break
    try:
        rep["status_end"] = link.request_status(3.0)  # notel: status is still published on request
    except Exception as e:
        rep["status_end"] = {"error": str(e)[:120]}
    try:
        link.close()
    except Exception:
        pass
    if a.read_log:
        try:
            rep["robot_log"] = read_log(a.port, a.robot_id)
        except Exception as e:
            rep["robot_log"] = {"error": str(e)[:200]}
    rep["end"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    save()
    print("->", out)


if __name__ == "__main__":
    main()
