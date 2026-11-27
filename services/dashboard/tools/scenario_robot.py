"""시험 동작 로봇 연결 (개인 시험용, 팀 과제와 별개) — 대시보드 --scenario 명령을 실제 MechDog 에 전달한다.

    python tools/scenario_robot.py install      # ① (USB 1회) 로봇에 개인 부팅 파일: 켜지면 스스로 집 와이파이 + 명령 서버
    python tools/scenario_robot.py wifi         # ② 와이파이로 조종 (케이블 없이, 로봇을 네트워크에서 찾음)
    python tools/scenario_robot.py wifi-setup   #    (부팅 파일 없이) USB 로 이번 한 번만 와이파이에 붙이기
    python tools/scenario_robot.py usb          #    USB 케이블로 조종
    python tools/scenario_robot.py probe        #    움직이지 않고 USB 로 연결·배터리만 확인

로봇 저장공간에는 아무것도 쓰지 않는다. 로봇 /main.py(dg_main.py)가 만들어 둔 `mechdog`, `_dg_imu` 를 쓴다.
와이파이: 로봇이 UDP 명령 서버(포트 8766)가 되고 PC 가 로봇에 접속한다 (PC 방화벽 설정 불필요).
  와이파이 이름·비밀번호는 services/localization/data/secrets/wifi.json 에서 읽어 USB 로 로봇 메모리에만 넘긴다 (출력·저장 안 함).
  접속 정보(로봇 IP, 토큰)는 data/scenario_robot.json (git 제외). 로봇을 껐다 켜면 wifi-setup 부터 다시.

    받음  dogistics/v1/robots/<id>/command      robot-command.v1 (mqtt_robot.py 와 같은 형식)
          move{distance_m} turn{angle_rad} set_posture{height_mm,duration_ms} run_preset_action{preset_name} stop
    보냄  dogistics/v1/robots/<id>/command/result   accepted → completed / superseded / failed / rejected
    받음  dogistics/v1/robots/all/heartbeat     대시보드 하트비트. 2 s 끊기면 멈춤

안전
- 로봇 안에 감시 스레드를 하나 둔다: PC 가 1.5 s 동안 신호를 안 주면 걷기를 멈춘다 (이 프로그램·케이블이 죽어도).
- 걷기·회전은 PC 가 시간을 재서 멈춘다 (전진 9.1 cm/s, 후진 6.8 cm/s — P0-2 보정표). 회전은 자이로로 목표 −2° 에서 멈춘다.
- 새 명령이 오면 이전 명령은 superseded, stop 은 즉시 move(0,0).
- 초음파 정지 없음 (호퍼 밑으로 들어가야 해서). 앞이 막혀도 멈추지 않으니 사람이 지켜본다.

전원 순서: 스위치 ON → USB 연결. 시작하면 1 s 동안 자이로 영점을 재므로 로봇을 건드리지 않는다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time

import secrets
import socket
from pathlib import Path

import paho.mqtt.client as mqtt
import serial

HERE = Path(__file__).resolve().parent.parent            # services/dashboard
WIFI_FILE = HERE.parent / "localization" / "data" / "secrets" / "wifi.json"
SESSION = HERE / "data" / "scenario_robot.json"
UDP_PORT = 8766

sys.stdout.reconfigure(errors="replace")

SPEED_FWD, SPEED_BACK = 9.1, 6.8            # cm/s, P0-2 보정표 (step 50 / -50)
RATE_L, RATE_R = 11.0, 10.1                  # deg/s, 시간 방식일 때
TURN_CMD, TURN_LEAD = 30, 2.0
SETTLE = 0.5
PRESET_MAX = 8.0
ALLOWED_PRESETS = {"stand_four_legs", "stand_two_legs", "sit_dowm", "go_prone", "scrape_a_bow", "handshake",
                   "left_foot_kick", "right_foot_kick", "stretch_oneself", "nodding_motion"}

# 로봇 쪽에 한 번 심는 코드: 감시 스레드(신호 끊기면 정지) + 자이로 적분
ROBOT_SETUP = r"""
import time
try:
    _sc['on'] = False
    time.sleep_ms(300)
except NameError:
    pass
_sc = {'on': True, 'hb': time.ticks_ms(), 'moving': False, 'yaw': 0.0, 'bias': 0.0, 'wd': False, 'gyro': False,
       'turn': 0.0, 'y0': 0.0, 't_end': 0}
def _sc_gz():
    return _dg_imu.read_gyro_data()[2]
if globals().get('_dg_imu') is not None:
    try:
        _n = 0; _s = 0.0; _t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), _t) < 1000:
            _s += _sc_gz(); _n += 1; time.sleep_ms(20)
        _sc['bias'] = _s / max(_n, 1); _sc['gyro'] = True
    except Exception:
        _sc['gyro'] = False
def _sc_loop():
    _sc['wd'] = True
    _t = time.ticks_ms()
    while _sc['on']:
        _n = time.ticks_ms()
        if _sc['gyro']:
            try:
                _sc['yaw'] += (_sc_gz() - _sc['bias']) * time.ticks_diff(_n, _t) / 1000.0
            except Exception:
                pass
        _t = _n
        if _sc['moving'] and time.ticks_diff(_n, _sc['hb']) > 1500:
            mechdog.move(0, 0); _sc['moving'] = False; _sc['turn'] = 0.0
        if _sc['turn'] and _sc['moving']:   # 로봇이 스스로 각도를 재서 멈춘다 (PC 는 가끔 확인만)
            if abs(_sc['yaw'] - _sc['y0']) >= abs(_sc['turn']) - 2.0 or time.ticks_diff(_n, _sc['t_end']) > 0:
                mechdog.move(0, 0); _sc['moving'] = False; _sc['turn'] = 0.0
        time.sleep_ms(20)
    _sc['wd'] = False
try:
    import _thread
    _thread.start_new_thread(_sc_loop, ())
except Exception as e:
    print('NO_THREAD', e)
time.sleep_ms(100)
def _sc_go(step, turn):
    _sc['hb'] = time.ticks_ms(); _sc['turn'] = 0.0; _sc['moving'] = (step != 0 or turn != 0); mechdog.move(step, turn)
def _sc_turn(deg, cmd, max_ms):
    _sc['hb'] = time.ticks_ms(); _sc['y0'] = _sc['yaw']; _sc['t_end'] = time.ticks_add(time.ticks_ms(), max_ms)
    _sc['turn'] = deg; _sc['moving'] = True; mechdog.move(0, cmd if deg > 0 else -cmd)
def _sc_tick():
    _sc['hb'] = time.ticks_ms()
    return [_sc['moving'], round(_sc['yaw'] - _sc['y0'], 1)]
"""


# 로봇 쪽 UDP 명령 서버. USB raw REPL 에서 띄워 두면 USB 를 빼도 배터리로 계속 돈다.
# 와이파이 비밀번호는 인자로만 받고 저장하지 않는다. 토큰이 맞는 요청만 실행한다.
ROBOT_NET = r"""
import network, socket, time, json
def _scnet(ssid, pw, tok, port):
    w = network.WLAN(network.STA_IF); w.active(True)
    if not w.isconnected():
        try:
            w.disconnect()   # 앞서 끊긴 뒤 '접속 중' 상태로 남아 있을 수 있다
        except Exception:
            pass
        time.sleep_ms(300)
        w.connect(ssid, pw)
        t = time.ticks_ms()
        while not w.isconnected():
            if time.ticks_diff(time.ticks_ms(), t) > 20000:
                print('SCNET FAIL wifi', w.status()); return
            time.sleep_ms(200)
    try:
        w.config(pm=0)
    except Exception:
        pass
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('0.0.0.0', port)); s.settimeout(1.0)
    print('SCNET READY', w.ifconfig()[0])
    g = globals(); last_id = None; last_rep = b''
    while True:
        try:
            if not w.isconnected():
                # 와이파이가 끊기면 (걷는 중에 끊긴 적 있음, 2026-11-22) 스스로 다시 붙는다. 감시 스레드가 이미 멈춰 둠
                print('SCNET wifi lost', w.status())
                try:
                    w.disconnect()
                except Exception:
                    pass
                time.sleep_ms(500)
                w.connect(ssid, pw)
                t = time.ticks_ms()
                while not w.isconnected() and time.ticks_diff(time.ticks_ms(), t) < 15000:
                    time.sleep_ms(200)
                if w.isconnected():
                    print('SCNET wifi back', w.ifconfig()[0])
                    s.close(); s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('0.0.0.0', port)); s.settimeout(1.0)
                continue
            try:
                data, addr = s.recvfrom(2048)
            except OSError:
                continue    # 1 s 동안 요청 없음 → 와이파이 상태 확인
            m = json.loads(data)
            if m.get('tok') != tok:
                continue
            if m.get('id') == last_id:
                s.sendto(last_rep, addr); continue
            try:
                if m.get('e'):
                    r = eval(m['c'], g)
                else:
                    exec(m['c'], g); r = None
                rep = {'id': m['id'], 'ok': 1, 'r': r}
            except Exception as e:
                rep = {'id': m['id'], 'ok': 0, 'err': repr(e)}
            last_id = m.get('id'); last_rep = json.dumps(rep); s.sendto(last_rep, addr)
        except KeyboardInterrupt:
            raise
        except Exception as e:
            print('SCNET err', e)
"""


class Repl:
    """USB raw REPL. 소프트 리셋(빈 Ctrl-D)은 절대 보내지 않는다 (펌웨어 크래시)."""

    def __init__(self, port: str):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        s.dtr = False      # CH340 DTR/RTS 가 바뀌면 ESP32 가 재부팅된다
        s.rts = False
        s.open()
        self.s = s
        self.lock = threading.Lock()
        s.write(b"\r\x03\x03")
        time.sleep(0.3)
        s.reset_input_buffer()
        s.write(b"\r\x01")
        self._until(b"raw REPL; CTRL-B to exit\r\n>", 5.0)

    def _until(self, marker: bytes, timeout: float) -> bytes:
        buf, t_end = b"", time.time() + timeout
        while time.time() < t_end:
            buf += self.s.read(4096)
            if marker in buf:
                return buf
        raise TimeoutError(f"로봇 응답 없음 (기다린 것 {marker!r}, 받은 것 {buf[-120:]!r}) — 전원 순서 확인 후 껐다 켜기")

    def exec(self, code: str, timeout: float = 5.0) -> str:
        if not code.strip():
            raise ValueError("빈 코드는 보내지 않음 (소프트 리셋 방지)")
        with self.lock:
            data = code.encode()
            for i in range(0, len(data), 64):
                self.s.write(data[i:i + 64])
                self.s.flush()
                if len(data) > 64:
                    time.sleep(0.02)
            self.s.write(b"\x04")
            buf = self._until(b"\x04", timeout)
            i = buf.find(b"OK")
            if i < 0:
                raise RuntimeError(f"raw REPL 이상: {buf[:80]!r}")
            buf = buf[i + 2:]
            while buf.count(b"\x04") < 2:
                buf += self._until(b"\x04", timeout)
            out, err, tail = buf.split(b"\x04", 2)
            if b">" not in tail:
                self._until(b">", 1.0)   # 다음 명령 앞에 남지 않게 프롬프트까지 읽는다
            if err.strip():
                raise RuntimeError("로봇 오류: " + err.decode(errors="replace").strip()[-300:])
            return out.decode(errors="replace").strip()

    def ev(self, expr: str):
        return json.loads(self.exec(f"import json as _j\nprint(_j.dumps({expr}))"))

    def launch(self, code: str, marker: bytes, timeout: float) -> str:
        """code 를 실행만 시키고(끝을 기다리지 않음) marker 가 든 줄을 돌려준다. 로봇은 그 코드를 계속 돌린다."""
        with self.lock:
            data = code.encode()
            for i in range(0, len(data), 64):
                self.s.write(data[i:i + 64])
                self.s.flush()
                time.sleep(0.02)
            self.s.write(b"\x04")
            buf, t_end = b"", time.time() + timeout
            while time.time() < t_end:
                buf += self.s.read(4096)
                for mk in (marker, b"SCNET FAIL"):
                    i = buf.find(mk)
                    if i >= 0 and b"\n" in buf[i:]:
                        return buf[i:buf.index(b"\n", i)].decode(errors="replace").strip()
                k = buf.find(b"OK")
                if k >= 0 and buf.count(b"\x04", k) >= 2:
                    out, err = buf[k + 2:].split(b"\x04")[:2]
                    raise RuntimeError("로봇: " + (err or out).decode(errors="replace").strip()[-300:])
            raise TimeoutError(f"{marker!r} 를 {timeout:.0f} s 안에 못 받음: {buf[-160:]!r}")

    def close(self, leave_running: bool = False):
        if leave_running:      # 로봇이 서버를 돌리는 중: 포트만 닫는다
            self.s.close()
            return
        try:
            self.s.write(b"\x02")   # 일반 REPL 로 돌려놓기
        finally:
            self.s.close()


class UdpLink:
    """와이파이 연결: 로봇 UDP 명령 서버에 코드 한 줄씩 보낸다 (Repl 과 같은 exec/ev). 응답이 없으면 다시 보낸다."""

    def __init__(self, ip: str, port: int, tok: str, timeout: float = 0.4, retries: int = 4):
        self.addr, self.tok, self.timeout, self.retries = (ip, port), tok, timeout, retries
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.mid = int(time.time() * 1000) % 1_000_000_000
        self.lost = 0

    def _call(self, code: str, is_eval: bool, timeout: float | None = None):
        with self.lock:
            self.mid += 1
            msg = json.dumps({"id": self.mid, "tok": self.tok, "e": 1 if is_eval else 0, "c": code}).encode()
            wait = timeout or self.timeout
            for _ in range(self.retries):
                self.sock.sendto(msg, self.addr)
                t_end = time.time() + wait
                while time.time() < t_end:
                    self.sock.settimeout(max(0.01, t_end - time.time()))
                    try:
                        data, _ = self.sock.recvfrom(4096)
                    except (socket.timeout, ConnectionResetError):
                        break
                    rep = json.loads(data)
                    if rep.get("id") != self.mid:
                        continue        # 앞서 다시 보낸 요청의 늦은 응답
                    if not rep.get("ok"):
                        raise RuntimeError("로봇 오류: " + str(rep.get("err"))[-300:])
                    return rep.get("r")
                self.lost += 1
            raise TimeoutError(f"로봇 {self.addr[0]} 응답 없음 (와이파이 끊김? 로봇 꺼짐?)")

    def exec(self, code: str, timeout: float | None = None) -> str:
        if len(code) > 700:   # 로봇 수신 버퍼 2048 B: 긴 코드는 나눠 보내 로봇에서 이어 붙인 뒤 실행
            self._call("_scb = ''", False)
            for i in range(0, len(code), 600):
                self._call(f"_scb += {code[i:i + 600]!r}", False)
            self._call("exec(_scb, globals())", False, timeout)
            return ""
        self._call(code, False, timeout)
        return ""

    def ev(self, expr: str):
        return self._call(expr, True)

    def close(self, leave_running: bool = False):
        self.sock.close()

    @staticmethod
    def discover(tok: str, hint_ip: str | None = None, port: int = UDP_PORT, wait: float = 3.0) -> str | None:
        """같은 와이파이에서 로봇을 찾는다 (브로드캐스트에 토큰이 맞는 로봇만 답함). 로봇 IP 또는 None."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        msg = json.dumps({"id": int(time.time() * 1000) % 1_000_000_000, "tok": tok, "e": 1, "c": "1"}).encode()
        targets = ["255.255.255.255"] + ([hint_ip.rsplit(".", 1)[0] + ".255", hint_ip] if hint_ip else [])
        t_end = time.time() + wait
        try:
            while time.time() < t_end:
                for t in targets:
                    try:
                        s.sendto(msg, (t, port))
                    except OSError:
                        pass
                s.settimeout(0.5)
                try:
                    _, addr = s.recvfrom(1024)
                    return addr[0]
                except (socket.timeout, ConnectionResetError):
                    continue
        finally:
            s.close()
        return None


def install_boot(a) -> None:
    """(USB 마지막 1회) 로봇에 개인 부팅 파일을 넣는다: 켜지면 스스로 집 와이파이 + 명령 서버. 팀 부팅 파일은 /dg_main.py 로 남김."""
    if not WIFI_FILE.is_file():
        raise SystemExit(f"와이파이 파일 없음: {WIFI_FILE}")
    cred = json.loads(WIFI_FILE.read_text(encoding="utf-8"))
    boot_src = (Path(__file__).resolve().parent / "robot" / "sc_main.py").read_text(encoding="utf-8")
    old = json.loads(SESSION.read_text(encoding="utf-8")) if SESSION.is_file() else {}
    tok = old.get("tok") or secrets.token_hex(8)
    repl = Repl(a.com)
    try:
        files = repl.ev("__import__('os').listdir('/')")
        main_head = "DG_BOOT_VERSION" if "main.py" in files and repl.ev("'DG_BOOT_VERSION' in open('main.py').read()") else ""
        if "dg_main.py" not in files:
            if "DG_BOOT_VERSION" not in main_head:
                raise SystemExit("로봇 /main.py 가 팀 dg_main 이 아니다 — 덮어쓰지 않고 멈춤 (확인 필요)")
            repl.exec("import os\nos.rename('main.py', 'dg_main.py')")
            print("팀 부팅 파일 → /dg_main.py 로 보관")

        def put(name: str, text: str):
            repl.exec(f"_f = open({name + '.tmp'!r}, 'w')")
            for i in range(0, len(text), 512):
                repl.exec(f"_f.write({text[i:i + 512]!r})")
            repl.exec("_f.close()")
            n = repl.ev(f"__import__('os').stat({name + '.tmp'!r})[6]")
            if n != len(text.encode()):
                raise RuntimeError(f"{name} 크기가 다름 ({n} != {len(text.encode())})")
            repl.exec(f"import os\ntry:\n    os.remove({name!r})\nexcept OSError:\n    pass\nos.rename({name + '.tmp'!r}, {name!r})")

        put("sc_main.py", boot_src)
        put("sc_wifi.json", json.dumps({"ssid": cred["ssid"], "password": cred["password"], "tok": tok}))
        put("main.py", "import os\n# 개인 시험 부팅 (/sc_disable 이 있으면 팀 dg_main)\n"
                       "exec(open('dg_main.py' if 'sc_disable' in os.listdir('/') else 'sc_main.py').read())\n")
        SESSION.parent.mkdir(parents=True, exist_ok=True)
        SESSION.write_text(json.dumps({**old, "tok": tok, "port": UDP_PORT, "boot": "sc_main",
                                       "installed": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=1), encoding="utf-8")
        print("설치 끝: /main.py → sc_main.py (집 와이파이 자동 접속). 팀 부팅으로 되돌리려면 /sc_disable 파일")
        print("이제 USB 분리 → 전원 스위치 OFF → ON (USB 없이). 눈 LED: 노랑 준비 → 파랑 와이파이 연결")
    finally:
        repl.close()


class Robot:
    def __init__(self, repl: Repl, log):
        self.r, self.log = repl, log

    def setup(self) -> dict:
        if not self.r.ev("globals().get('mechdog') is not None"):
            raise RuntimeError("mechdog 없음 — 부팅 때 서보가 초기화되지 않았다 (배터리 스위치 OFF 로 USB 만 꽂힘?). "
                               "USB 분리 → 스위치 OFF → ON → USB 연결")
        # 개인 부팅 파일(sc_main)이 켤 때 이미 감시 스레드·자이로 영점을 준비해 둔다 → 다시 보내지 않는다
        # (긴 코드를 몰아 보내던 중 와이파이가 끊긴 적 있음, 2026-11-22)
        if not self.r.ev("'_sc_tick' in globals() and _sc['wd']"):
            self.r.exec(ROBOT_SETUP, timeout=8.0)
        wd, gyro = self.r.ev("[_sc['wd'], _sc['gyro']]")
        return {"watchdog": bool(wd), "gyro": bool(gyro)}

    def battery_v(self) -> float:
        return self.r.ev("__import__('Hiwonder').Battery_power()") / 1000

    def tilt(self) -> list:
        return self.r.ev("[round(x, 1) for x in (_dg_imu.read_angle() if globals().get('_dg_imu') else [0, 0])]")

    def go(self, step: int, turn: int):
        self.r.exec(f"_sc_go({int(step)}, {int(turn)})")

    def kick(self):          # 감시 스레드에 "PC 살아 있음"
        self.r.exec("_sc['hb'] = __import__('time').ticks_ms()")

    def stop(self):
        self.r.exec("_sc['moving'] = False\nmechdog.move(0, 0)")

    def yaw(self) -> float:
        return float(self.r.ev("_sc['yaw']"))

    def turn(self, deg: float, max_s: float):
        self.r.exec(f"_sc_turn({float(deg)}, {TURN_CMD}, {int(max_s * 1000)})")

    def tick(self) -> tuple[bool, float]:
        """감시 신호 + (아직 도는 중?, 지금까지 돈 각도) 를 한 번에."""
        moving, turned = self.r.ev("_sc_tick()")
        return bool(moving), float(turned)

    def posture(self, h: float, ms: int):
        if h == 0:
            self.r.exec(f"mechdog.set_default_pose(duration={int(ms)})")
        else:
            self.r.exec(f"mechdog.set_pose([0, 0, {float(h)}], [0, 0, 0], {int(ms)})")

    def action(self, name: str):
        # 내장 동작은 로봇 안에서 스레드를 새로 만든다. 메모리가 모자라면 "can't create thread" →
        # 11-24 뒷다리로 선 채 응답 없음. 매번 먼저 메모리를 정리한다.
        self.r.exec(f"import gc\ngc.collect()\nmechdog.action_run({name!r})")

    def action_over(self) -> bool:
        return bool(self.r.ev("bool(mechdog.action_is_over())"))


class Bridge:
    def __init__(self, robot: Robot, gyro: bool, args):
        self.robot, self.gyro, self.a = robot, gyro, args
        p = args.prefix
        self.t_cmd, self.t_res, self.t_hb = f"{p}/{args.robot_id}/command", f"{p}/{args.robot_id}/command/result", f"{p}/all/heartbeat"
        self.active: tuple[str, threading.Event] | None = None
        self.mx = threading.Lock()
        self.last_hb: float | None = None
        self.last_seq = -1
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"usb-scn-{args.robot_id}")
        self.c.on_connect = lambda cl, *_: cl.subscribe([(self.t_cmd, 1), (self.t_hb, 0)])
        self.c.on_message = self.on_msg

    def res(self, cid, status, code=None, msg=""):
        self.c.publish(self.t_res, json.dumps({"schema_version": "command-result.v1", "command_id": cid,
                                               "robot_id": self.a.robot_id, "status": status,
                                               "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                               "error": None if code is None else {"code": code, "message": msg}}))

    def hb_ok(self) -> bool:
        return self.last_hb is not None and time.time() - self.last_hb < 2.0

    def on_msg(self, _c, _u, m):
        if m.topic == self.t_hb:
            self.last_hb = time.time()
            return
        try:
            cmd = json.loads(m.payload)
        except ValueError:
            return
        if cmd.get("robot_id") != self.a.robot_id or cmd.get("schema_version") != "robot-command.v1":
            return
        cid, act, p = cmd.get("command_id"), cmd.get("action"), cmd.get("parameters") or {}
        seq = cmd.get("sequence")
        if isinstance(seq, int):
            if seq <= self.last_seq:
                self.res(cid, "rejected", "invalid_parameters", "stale sequence")
                return
            self.last_seq = seq
        if act in ("stop", "emergency_stop"):
            self.supersede()
            try:
                self.robot.stop()
            except Exception as e:
                print("stop 실패:", e)
            self.res(cid, "accepted"); self.res(cid, "completed")
            print("■ STOP")
            return
        if act in ("move", "turn", "run_preset_action") and not self.hb_ok():
            self.res(cid, "rejected", "safety_stop", "no PC heartbeat")
            return
        if act == "run_preset_action" and p.get("preset_name") not in ALLOWED_PRESETS:
            self.res(cid, "rejected", "invalid_parameters", f"preset_name must be one of {sorted(ALLOWED_PRESETS)}")
            return
        if act == "set_posture" and not (-25 <= p.get("height_mm", 0) <= 15):
            self.res(cid, "rejected", "invalid_parameters", "height_mm in [-25, 15]")
            return
        if act not in ("move", "turn", "set_posture", "run_preset_action"):
            self.res(cid, "rejected", "unsupported_action", str(act))
            return
        ev = threading.Event()
        self.supersede()
        with self.mx:
            self.active = (cid, ev)
        self.res(cid, "accepted")
        threading.Thread(target=self.run, args=(cid, act, p, ev), daemon=True).start()

    def supersede(self):
        with self.mx:
            if self.active:
                cid, ev = self.active
                ev.set()
                self.res(cid, "superseded")
                self.active = None

    def finish(self, cid, status="completed", code=None, msg=""):
        with self.mx:
            if not self.active or self.active[0] != cid:
                return
            self.active = None
        self.res(cid, status, code, msg)

    def walk(self, ev: threading.Event, step: int, turn: int, until) -> bool:
        """걷다가 until() 이 참이면 멈춘다. 끊김(새 명령·하트비트 끊김)이면 False."""
        self.robot.go(step, turn)
        while not until():
            if ev.wait(0.3):     # 통신량을 줄인다 (0.1 s 마다 보내던 중 와이파이가 끊긴 적 있음)
                return False
            if not self.hb_ok():
                self.robot.stop()
                raise RuntimeError("대시보드 하트비트 끊김 → 정지")
            self.robot.kick()
        self.robot.stop()
        return True

    def run(self, cid, act, p, ev):
        try:
            if act == "move":
                d = float(p["distance_m"])
                t = abs(d) * 100 / (SPEED_FWD if d > 0 else SPEED_BACK)
                print(f"▶ move {d * 100:+.0f} cm ({t:.1f} s)")
                t_end = time.time() + t
                if not self.walk(ev, 50 if d > 0 else -50, 0, lambda: time.time() >= t_end):
                    return
            elif act == "turn":
                deg = math.degrees(float(p["angle_rad"]))
                left = deg > 0
                print(f"▶ turn {deg:+.0f}°" + (" (자이로, 로봇이 스스로 멈춤)" if self.gyro else " (시간)"))
                if self.gyro:
                    self.robot.turn(deg, abs(deg) / min(RATE_L, RATE_R) * 2 + 1)
                    turned = 0.0
                    while True:
                        if ev.wait(0.3):
                            return
                        if not self.hb_ok():
                            self.robot.stop()
                            raise RuntimeError("대시보드 하트비트 끊김 → 정지")
                        moving, turned = self.robot.tick()
                        if not moving:
                            break
                    print(f"  돌아간 각도 {turned:+.1f}°")
                else:
                    t_end = time.time() + abs(deg) / (RATE_L if left else RATE_R)
                    if not self.walk(ev, 0, TURN_CMD if left else -TURN_CMD, lambda: time.time() >= t_end):
                        return
            elif act == "set_posture":
                h, ms = p.get("height_mm", 0), int(p.get("duration_ms", 800))
                print(f"▶ 자세 {h} mm")
                self.robot.posture(h, ms)
                if ev.wait(ms / 1000):
                    return
            elif act == "run_preset_action":
                name = p["preset_name"]
                print(f"▶ 내장 동작 {name}")
                self.robot.action(name)
                t0 = time.time()
                while time.time() - t0 < PRESET_MAX:
                    if ev.wait(0.2):
                        return
                    if time.time() - t0 > 0.5 and self.robot.action_over():
                        break
                print(f"  {time.time() - t0:.1f} s")
            if ev.wait(SETTLE):
                return
            self.finish(cid)
        except Exception as e:
            try:
                self.robot.stop()
            except Exception:
                pass
            print("✖", e)
            # 와이파이 끊김은 robot_unreachable: 대시보드는 순서를 '멈춤'으로 두고, 다시 붙으면 '다시 시작' 으로 이어 간다
            code = "robot_unreachable" if isinstance(e, TimeoutError) else "robot_error"
            self.finish(cid, "failed", code, str(e)[:200])


def wifi_setup(a) -> None:
    """USB 로 꽂힌 로봇을 집 와이파이에 붙이고 UDP 명령 서버를 띄운다. 끝나면 USB 를 빼도 된다."""
    if not WIFI_FILE.is_file():
        raise SystemExit(f"와이파이 파일 없음: {WIFI_FILE} ({{\"ssid\": ..., \"password\": ...}})")
    cred = json.loads(WIFI_FILE.read_text(encoding="utf-8"))
    repl = Repl(a.com)
    try:
        print(f"배터리 {Robot(repl, print).battery_v():.2f} V")
        if not repl.ev("globals().get('mechdog') is not None"):
            raise SystemExit("mechdog 없음 — 전원 순서 확인: USB 분리 → 스위치 OFF → ON → USB 연결")
        # 앞서 띄운 서버가 있었다면 USB 연결(Ctrl-C) 때 이미 멈췄다 → 새로 띄운다
        repl.exec(ROBOT_NET)
        tok = secrets.token_hex(8)
        print("와이파이 접속 중 (최대 20 s)…")
        line = repl.launch(f"_scnet({cred['ssid']!r}, {cred['password']!r}, {tok!r}, {UDP_PORT})\n", b"SCNET READY", 30)
        if not line.startswith("SCNET READY"):
            raise SystemExit("와이파이 접속 실패 (" + line.replace("SCNET FAIL", "").strip() + ") — 2.4 GHz 인지, 공유기와 거리 확인")
        ip = line.split()[-1]
        SESSION.parent.mkdir(parents=True, exist_ok=True)
        SESSION.write_text(json.dumps({"ip": ip, "port": UDP_PORT, "tok": tok,
                                       "created": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=1), encoding="utf-8")
        link = UdpLink(ip, UDP_PORT, tok)
        v = link.ev("__import__('Hiwonder').Battery_power()")
        print(f"와이파이 준비 끝: 로봇 IP {ip}, 와이파이로 배터리 {v / 1000:.2f} V 읽음")
        print("이제 USB 를 빼도 됩니다 (로봇 전원은 켜 둔 채). 다음: python tools/scenario_robot.py wifi")
        link.close()
    finally:
        repl.close(leave_running=True)


def connect_wifi(wait_s: float = 60.0) -> UdpLink:
    """저장된 IP 로 먼저 해 보고, 안 되면 같은 와이파이에서 로봇을 찾는다 (로봇이 켜지는 중이면 기다림)."""
    if not SESSION.is_file():
        raise SystemExit("접속 정보 없음 — 먼저 install (USB 1회)")
    ss = json.loads(SESSION.read_text(encoding="utf-8"))
    ip = ss.get("ip")
    if ip:
        link = UdpLink(ip, ss["port"], ss["tok"], timeout=0.5, retries=2)
        try:
            link.ev("1")
            link.timeout, link.retries = 0.4, 4
            return link
        except Exception:
            link.close()
    print("로봇 찾는 중 (같은 와이파이, 최대 %d s)…" % wait_s)
    t_end = time.time() + wait_s
    while time.time() < t_end:
        found = UdpLink.discover(ss["tok"], ip)
        if found:
            if found != ip:
                ss["ip"] = found
                SESSION.write_text(json.dumps(ss, indent=1), encoding="utf-8")
            print(f"로봇 찾음: {found}")
            return UdpLink(found, ss["port"], ss["tok"])
    raise SystemExit("로봇을 못 찾았다 — 로봇 전원, 눈 LED 파랑(와이파이 연결)인지 확인")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=["install", "wifi-setup", "wifi", "usb", "probe"])
    ap.add_argument("--com", default="COM5")
    ap.add_argument("--host", default="127.0.0.1", help="MQTT 브로커 (대시보드와 같은 것)")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--robot-id", default="mechdog-01")
    ap.add_argument("--prefix", default="dogistics/v1/robots")
    a = ap.parse_args()

    if a.mode == "install":
        install_boot(a)
        return
    if a.mode == "wifi-setup":
        wifi_setup(a)
        return
    if a.mode == "wifi":
        link = connect_wifi()
        where = f"와이파이 {link.addr[0]}"
    else:
        link = Repl(a.com)
        where = f"USB {a.com}"
    robot = Robot(link, print)
    try:
        print(f"[{where}] 배터리 {robot.battery_v():.2f} V, 기울기 roll/pitch {robot.tilt()}")
        if a.mode == "probe":
            print("mechdog:", link.ev("globals().get('mechdog') is not None"), " imu:", link.ev("globals().get('_dg_imu') is not None"))
            return
        print("자이로 영점 1 s — 로봇을 건드리지 마세요")
        info = robot.setup()
        print(f"로봇 준비: 감시 스레드 {'켜짐' if info['watchdog'] else '없음(!)'}, 자이로 회전 {'켜짐' if info['gyro'] else '없음 → 시간 방식'}")
        if not info["watchdog"]:
            print("  ※ 감시 스레드를 못 만들었다: 연결이 끊기면 로봇이 계속 걸을 수 있다. 전원 스위치를 손 닿는 곳에.")
        b = Bridge(robot, info["gyro"], a)

        def keepalive():   # 가만히 있을 때도 연결 확인 (끊김·복구는 한 번씩만 알림)
            ok, lost_at = True, time.time()
            while True:
                time.sleep(1.0)
                try:
                    robot.kick()
                    if not ok:
                        print("● 로봇 연결 복구 — 대시보드에서 '다시 시작' 하면 이어서")
                    ok = True
                except Exception:
                    if ok:
                        print("○ 로봇 연결 끊김 — 로봇이 와이파이에 다시 붙기를 기다리는 중 (로봇은 1.5 s 안에 스스로 멈춤)")
                        lost_at = time.time()
                    ok = False
                    # 로봇이 스스로 재부팅해 IP 가 바뀌었을 수 있다 → 5 s 넘게 끊기면 다시 찾는다
                    if a.mode == "wifi" and time.time() - lost_at > 5:
                        ss = json.loads(SESSION.read_text(encoding="utf-8"))
                        found = UdpLink.discover(ss["tok"], link.addr[0], wait=1.5)
                        if found and found != link.addr[0]:
                            print(f"  로봇 새 IP {found}")
                            link.addr = (found, link.addr[1])
                            ss["ip"] = found
                            SESSION.write_text(json.dumps(ss, indent=1), encoding="utf-8")
                        lost_at = time.time()
        threading.Thread(target=keepalive, daemon=True).start()
        b.c.connect(a.host, a.port)
        print(f"대기 중: {b.t_cmd} (브로커 {a.host}:{a.port}). Ctrl+C 로 끝 (로봇 정지)")
        b.c.loop_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            robot.stop()
            link.exec("_sc['on'] = False")
        except Exception:
            pass
        link.close(leave_running=a.mode == "wifi")
        print("끝 — 로봇 정지")


if __name__ == "__main__":
    main()
