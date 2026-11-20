#!/usr/bin/env python3
"""카메라 여러 대 동시 수신 시험 (Part D) — 카메라마다 fps, 그동안 로봇 명령 응답 시간.

카메라(ESP32-S3)를 공유기에 붙여(STA 모드) 카메라마다 주소가 생긴 뒤 쓴다. 영상은 프레임 수와 간격만 세고
**저장하지 않는다** (카메라에 집·현장이 찍힘).

순서 (한 번 실행에 모두):
  1. 기준: 카메라 없이 로봇 명령 응답(PING) 시간
  2. 카메라 1대씩 따로: 카메라별 fps
  3. 모든 카메라 동시: 카메라별 fps + 그동안 로봇 PING 응답 시간

합격 기준 (제안): 동시 수신 때 카메라마다 5 fps 이상, 로봇 PING 응답 p95 1초 이하.

    python multicam_bench.py --cam mechdog-01=http://192.168.0.21:81/stream --cam mechdog-02=http://192.168.0.22:81/stream ...
    python multicam_bench.py --cam ... --robot mechdog-03 --mqtt-host 192.168.0.10 --mqtt-port 1883 --secrets <mqtt.json>
    python multicam_bench.py --selftest          카메라 없이 가짜 카메라 4대로 도구가 도는지 확인

로봇 PING: 팀장님 브리지(dgmqtt)의 PING 명령(`dogistics/robots/<id>/command`, 응답 `command_result` reason "pong").
세션 번호가 필요하다 (`--session`, 없으면 localization 의 mqtt_session.json). 브로커 비밀번호는 `--secrets`
(localization data/secrets/mqtt.json 의 "pc") — 출력하지 않는다.
기록: data/multicam_bench/<시각>.json (프레임 수·간격·응답 시간만, 영상 없음).
"""
from __future__ import annotations

import argparse
import json
import statistics
import threading
import time
import urllib.request
from datetime import datetime, timezone
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
LOC_DATA = REPO / "services" / "localization" / "data"
PASS_FPS = 5.0
PASS_RTT_P95_S = 1.0


def q(xs, p):
    if not xs:
        return None
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p * (len(xs) - 1))))]


# ---------------------------------------------------------------- 카메라
class CamCounter(threading.Thread):
    """MJPEG 스트림을 받아 JPEG 시작·끝 표시로 프레임만 센다 (디코딩·저장 없음). 끊기면 다시 연결."""

    def __init__(self, name, url, stop: threading.Event):
        super().__init__(daemon=True)
        self.name_, self.url, self.stop = name, url, stop
        self.times: list[float] = []
        self.chunks: list[tuple[float, int]] = []   # (받은 시각, 바이트)
        self.reconnects = 0
        self.error = None

    def run(self):
        while not self.stop.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=5) as r:
                    buf = b""
                    while not self.stop.is_set():
                        chunk = r.read(4096)
                        if not chunk:
                            break
                        self.chunks.append((time.monotonic(), len(chunk)))
                        buf += chunk
                        while True:
                            a = buf.find(b"\xff\xd8")
                            b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                            if a < 0 or b < 0:
                                buf = buf[a:] if a > 0 else buf[-2:] if a < 0 else buf
                                break
                            self.times.append(time.monotonic())
                            buf = buf[b + 2:]
            except Exception as e:  # noqa: BLE001
                self.error = f"{type(e).__name__}: {e}"[:120]
            if not self.stop.is_set():
                self.reconnects += 1
                time.sleep(0.5)

    def stats(self, t0, t1):
        ts = [t for t in self.times if t0 <= t <= t1]
        gaps = [b - a for a, b in zip(ts, ts[1:])]
        dur = t1 - t0
        return {"frames": len(ts), "fps": round(len(ts) / dur, 2) if dur > 0 else None,
                "gap_p95_s": round(q(gaps, 0.95), 3) if gaps else None, "gap_max_s": round(max(gaps), 3) if gaps else None,
                "kbps": round(sum(n for t, n in self.chunks if t0 <= t <= t1) * 8 / 1000 / dur, 1) if dur > 0 else None,
                "reconnects": self.reconnects, "error": self.error}


def measure_cams(cams: dict[str, str], secs: float, pinger=None) -> tuple[dict, dict | None]:
    stop = threading.Event()
    th = {n: CamCounter(n, u, stop) for n, u in cams.items()}
    for t in th.values():
        t.start()
    time.sleep(1.0)   # 연결·첫 프레임 대기는 빼고 잼
    t0 = time.monotonic()
    rtt = pinger.run(secs) if pinger else (time.sleep(secs) or None)
    t1 = time.monotonic()
    stop.set()
    return {n: t.stats(t0, t1) for n, t in th.items()}, rtt


# ---------------------------------------------------------------- 로봇 PING (팀장님 브리지 형식)
class Pinger:
    def __init__(self, host, port, robot_id, session, user=None, password=None, period_s=0.5):
        import paho.mqtt.client as mqtt
        self.rid, self.session, self.period = robot_id, session, period_s
        self.base = f"dogistics/robots/{robot_id}"
        self.tel, self.results, self.cv = None, {}, threading.Condition()
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"dogistics-multicam-{int(time.time()) % 10000}")
        if user:
            self.c.username_pw_set(user, password)
        self.c.on_message = self._on_msg
        ok = threading.Event()
        self.c.on_connect = lambda c, u, f, rc, p=None: (c.subscribe(f"{self.base}/telemetry", 0),
                                                         c.subscribe(f"{self.base}/command_result", 0), ok.set())
        self.c.connect(host, port, keepalive=10)
        self.c.loop_start()
        if not ok.wait(5):
            raise SystemExit(f"브로커 {host}:{port} 연결 실패")
        end = time.monotonic() + 5
        while self.tel is None and time.monotonic() < end:
            time.sleep(0.1)
        if self.tel is None:
            raise SystemExit(f"{robot_id} 텔레메트리가 안 옴 (로봇 브리지 켜져 있는지 확인)")
        self.n = 0

    def _on_msg(self, c, u, m):
        try:
            d = json.loads(m.payload)
        except ValueError:
            return
        with self.cv:
            if m.topic.endswith("/telemetry"):
                self.tel = d
            else:
                self.results.setdefault(d.get("command_id"), time.monotonic())
            self.cv.notify_all()

    def ping(self, timeout=3.0):
        self.n += 1
        cid = f"mc-{int(time.time())}-{self.n}"
        msg = {"command_id": cid, "session_id": self.session, "boot_id": (self.tel or {}).get("boot_id"),
               "sequence": None, "action": "PING", "parameters": {}, "max_duration_ms": None,
               "robot_t_ms": (self.tel or {}).get("t_ms"), "ttl_ms": 1000,
               "timestamp": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"}
        t0 = time.monotonic()
        self.c.publish(f"{self.base}/command", json.dumps(msg, separators=(",", ":")), qos=1)
        with self.cv:
            end = t0 + timeout
            while cid not in self.results and time.monotonic() < end:
                self.cv.wait(end - time.monotonic())
        t = self.results.get(cid)
        return None if t is None else t - t0

    def run(self, secs):
        rtts, lost, end = [], 0, time.monotonic() + secs
        while time.monotonic() < end:
            r = self.ping()
            if r is None:
                lost += 1
            else:
                rtts.append(r)
            time.sleep(self.period)
        return {"sent": len(rtts) + lost, "lost": lost, "p50_s": round(q(rtts, 0.5), 3) if rtts else None,
                "p95_s": round(q(rtts, 0.95), 3) if rtts else None, "max_s": round(max(rtts), 3) if rtts else None}

    def close(self):
        self.c.loop_stop()
        self.c.disconnect()


# ---------------------------------------------------------------- 가짜 카메라 (자체 시험용)
def fake_cameras(fps_list):
    """로컬에 가짜 MJPEG 서버를 띄움 (작은 고정 JPEG 바이트). 주소 목록 반환."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    jpg = b"\xff\xd8" + b"\x00" * 9000 + b"\xff\xd9"   # 320x240 MJPEG 한 장 크기쯤
    urls = []
    for fps in fps_list:
        class H(BaseHTTPRequestHandler):
            rate = fps

            def do_GET(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                        time.sleep(1 / self.rate)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass

            def log_message(self, *a):
                pass
        srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        urls.append(f"http://127.0.0.1:{srv.server_address[1]}/stream")
    return urls


# ---------------------------------------------------------------- 실행
def main():
    ap = argparse.ArgumentParser(description="카메라 여러 대 동시 수신 fps + 로봇 명령 응답 시험")
    ap.add_argument("--cam", action="append", default=[], help="이름=MJPEG 주소 (여러 번)")
    ap.add_argument("--secs", type=float, default=20.0, help="단계마다 재는 시간")
    ap.add_argument("--robot", help="PING 보낼 로봇 (예: mechdog-03). 없으면 카메라만")
    ap.add_argument("--mqtt-host", default="127.0.0.1")
    ap.add_argument("--mqtt-port", type=int, default=1883)
    ap.add_argument("--secrets", default=str(LOC_DATA / "secrets" / "mqtt.json"), help='브로커 계정 JSON ("pc" 사용)')
    ap.add_argument("--session", help="브리지 세션 번호 (없으면 localization mqtt_session.json)")
    ap.add_argument("--out", default=str(REPO / "data" / "multicam_bench"))
    ap.add_argument("--selftest", action="store_true", help="가짜 카메라 4대로 도구 확인 (로봇 없음)")
    a = ap.parse_args()

    if a.selftest:
        cams = dict(zip(["fake-01", "fake-02", "fake-03", "fake-04"], fake_cameras([10, 9, 8, 6])))
        a.secs = min(a.secs, 5.0)
    else:
        cams = dict(c.split("=", 1) for c in a.cam)
    if not cams:
        raise SystemExit("--cam 이름=주소 를 하나 이상 주거나 --selftest")

    pinger = None
    if a.robot:
        user = pw = None
        sp = Path(a.secrets)
        if sp.is_file():
            pc = json.loads(sp.read_text(encoding="utf-8")).get("pc", {})
            user, pw = pc.get("user"), pc.get("password")
        sess = a.session
        sf = LOC_DATA / "outputs" / "robot_bridge" / "mqtt_session.json"
        if not sess and sf.is_file():
            sess = json.loads(sf.read_text(encoding="utf-8")).get("session_id")
        if not sess:
            raise SystemExit("--session 이 필요함 (로봇 브리지 세션 번호)")
        pinger = Pinger(a.mqtt_host, a.mqtt_port, a.robot, sess, user, pw)

    res = {"time": datetime.now().isoformat(timespec="seconds"), "secs": a.secs, "cams": list(cams)}
    if pinger:
        print(f"[1] 기준: 카메라 없이 {a.robot} PING {a.secs:.0f}s")
        res["ping_alone"] = pinger.run(a.secs)
        print(f"    {res['ping_alone']}")
    print(f"[2] 카메라 1대씩 ({a.secs:.0f}s 씩)")
    res["alone"] = {}
    for n, u in cams.items():
        st, _ = measure_cams({n: u}, a.secs)
        res["alone"][n] = st[n]
        print(f"    {n:10s} {st[n]['fps']} fps, 간격 p95 {st[n]['gap_p95_s']}s, {st[n]['kbps']} kbps"
              + (f", 오류 {st[n]['error']}" if st[n]["frames"] == 0 else ""))
    print(f"[3] {len(cams)}대 동시 ({a.secs:.0f}s)" + (f" + {a.robot} PING" if pinger else ""))
    res["together"], res["ping_together"] = measure_cams(cams, a.secs, pinger)
    for n, st in res["together"].items():
        print(f"    {n:10s} {st['fps']} fps (혼자 {res['alone'][n]['fps']}), 간격 최대 {st['gap_max_s']}s, "
              f"{st['kbps']} kbps, 재연결 {st['reconnects']}")
    if pinger:
        print(f"    PING {res['ping_together']}")
        pinger.close()

    ok_fps = all((st["fps"] or 0) >= PASS_FPS for st in res["together"].values())
    ok_rtt = (not pinger) or ((res["ping_together"]["p95_s"] or 9) <= PASS_RTT_P95_S and res["ping_together"]["lost"] == 0)
    res["pass"] = {"fps_ge_5": ok_fps, "ping_p95_le_1s": ok_rtt if pinger else None}
    print(f"\n합격 기준: 카메라마다 {PASS_FPS:.0f} fps 이상 {'OK' if ok_fps else 'NO'}"
          + (f", PING p95 {PASS_RTT_P95_S:.0f}s 이하·손실 0 {'OK' if ok_rtt else 'NO'}" if pinger else ""))
    if not a.selftest:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"{datetime.now().strftime('%Y-%m-%d-%H%M%S')}.json"
        p.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"기록: {p}")


if __name__ == "__main__":
    main()
