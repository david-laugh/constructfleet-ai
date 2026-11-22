# sc_main.py — 개인 시험용 로봇 부팅 프로그램 (팀 과제와 별개, MicroPython, MechDog)
#
# 켜지면: 서보·초음파·IMU 준비 → 감시 스레드(PC 신호 1.5 s 끊기면 정지) → 집 와이파이 접속 → UDP 명령 서버(8766).
# PC 쪽: services/dashboard/tools/scenario_robot.py wifi (네트워크에서 로봇을 스스로 찾는다).
# 와이파이가 끊기고 20 s 안에 다시 못 붙으면 스스로 재부팅한다 (끊긴 뒤에는 재부팅 전까지 못 붙음, 2026-11-22 실측).
#
# 로봇 파일:  /main.py (작은 시작 파일) → /sc_main.py (이 파일), 설정 /sc_wifi.json {"ssid", "password", "tok"}
# 팀 부팅으로 되돌리기: /sc_disable 파일을 만들면 다음 부팅부터 /dg_main.py (팀 dg_main) 실행.
# 켤 때 1 s 동안 자이로 영점을 잰다 — 켠 직후 로봇을 움직이지 않는다.

import time
import json
import network
import socket
import machine
import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

PORT = 8766
MIN_SERVO_MV = 6000

try:
    _bat = int(Hiwonder.Battery_power())
except Exception:
    _bat = -1
mechdog = MechDog() if _bat >= MIN_SERVO_MV else None
i2c1 = Hiwonder_IIC.IIC(1)
i2csonar = Hiwonder_IIC.I2CSonar(i2c1)
try:
    _dg_imu = Hiwonder_IIC.QMI8658(i2c1)
except Exception:
    _dg_imu = None


def _led(r, g, b):
    try:
        i2csonar.setRGB(0, r, g, b)
    except Exception:
        pass


def _log(msg):
    try:
        with open("sc_log.txt", "a") as f:
            f.write("%d %s\n" % (time.ticks_ms(), msg))
    except Exception:
        pass


_led(0x40, 0x40, 0x00)   # 노랑 = 준비 중
_log("boot bat=%d servo=%s reset=%s" % (_bat, mechdog is not None, machine.reset_cause()))

# ---- 감시 스레드 + 자이로 (PC 의 scenario_robot.py 가 같은 코드를 다시 보내 영점을 새로 잡을 수 있다)
_sc = {'on': True, 'hb': time.ticks_ms(), 'moving': False, 'yaw': 0.0, 'bias': 0.0, 'wd': False, 'gyro': False,
       'turn': 0.0, 'y0': 0.0, 't_end': 0}


def _sc_gz():
    return _dg_imu.read_gyro_data()[2]


if _dg_imu is not None:
    try:
        time.sleep_ms(500)
        _n = 0
        _s = 0.0
        _t = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), _t) < 1000:
            _s += _sc_gz()
            _n += 1
            time.sleep_ms(20)
        _sc['bias'] = _s / max(_n, 1)
        _sc['gyro'] = True
    except Exception:
        _sc['gyro'] = False


def _sc_loop():
    _sc['wd'] = True
    t0 = time.ticks_ms()
    while _sc['on']:
        n = time.ticks_ms()
        if _sc['gyro']:
            try:
                _sc['yaw'] += (_sc_gz() - _sc['bias']) * time.ticks_diff(n, t0) / 1000.0
            except Exception:
                pass
        t0 = n
        if _sc['moving'] and time.ticks_diff(n, _sc['hb']) > 1500:
            mechdog.move(0, 0)
            _sc['moving'] = False
            _sc['turn'] = 0.0
        if _sc['turn'] and _sc['moving']:
            if abs(_sc['yaw'] - _sc['y0']) >= abs(_sc['turn']) - 2.0 or time.ticks_diff(n, _sc['t_end']) > 0:
                mechdog.move(0, 0)
                _sc['moving'] = False
                _sc['turn'] = 0.0
        time.sleep_ms(20)
    _sc['wd'] = False


def _sc_go(step, turn):
    _sc['hb'] = time.ticks_ms()
    _sc['turn'] = 0.0
    _sc['moving'] = (step != 0 or turn != 0)
    mechdog.move(step, turn)


def _sc_turn(deg, cmd, max_ms):
    _sc['hb'] = time.ticks_ms()
    _sc['y0'] = _sc['yaw']
    _sc['t_end'] = time.ticks_add(time.ticks_ms(), max_ms)
    _sc['turn'] = deg
    _sc['moving'] = True
    mechdog.move(0, cmd if deg > 0 else -cmd)


def _sc_tick():
    _sc['hb'] = time.ticks_ms()
    return [_sc['moving'], round(_sc['yaw'] - _sc['y0'], 1)]


if mechdog is not None:
    try:
        import _thread
        _thread.start_new_thread(_sc_loop, ())
    except Exception as e:
        _log("no thread %r" % (e,))


# ---- 와이파이 + UDP 명령 서버
def _wifi(w, ssid, pw, wait_ms):
    try:
        w.disconnect()
    except Exception:
        pass
    time.sleep_ms(300)
    w.connect(ssid, pw)
    t = time.ticks_ms()
    while not w.isconnected() and time.ticks_diff(time.ticks_ms(), t) < wait_ms:
        time.sleep_ms(200)
    return w.isconnected()


def _serve():
    cfg = json.load(open("sc_wifi.json"))
    ssid, pw, tok = cfg["ssid"], cfg["password"], cfg["tok"]
    w = network.WLAN(network.STA_IF)
    w.active(True)
    if not _wifi(w, ssid, pw, 20000):
        _log("wifi fail %s -> reset" % w.status())
        _led(0x40, 0x00, 0x00)
        time.sleep_ms(3000)
        machine.reset()
    try:
        w.config(pm=0)
    except Exception:
        pass
    _log("wifi up %s" % w.ifconfig()[0])
    _led(0x00, 0x00, 0x40)   # 파랑 = 와이파이 연결, 명령 대기
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", PORT))
    s.settimeout(1.0)
    g = globals()
    last_id = None
    last_rep = b""
    while True:
        try:
            if not w.isconnected():
                if mechdog is not None:
                    mechdog.move(0, 0)
                _sc['moving'] = False
                _led(0x40, 0x00, 0x00)   # 빨강 = 와이파이 끊김
                _log("wifi lost %s" % w.status())
                if not _wifi(w, ssid, pw, 20000):
                    _log("rejoin fail -> reset")
                    time.sleep_ms(500)
                    machine.reset()      # 끊긴 뒤에는 재부팅해야 다시 붙는다
                _led(0x00, 0x00, 0x40)
                s.close()
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.bind(("0.0.0.0", PORT))
                s.settimeout(1.0)
                continue
            try:
                data, addr = s.recvfrom(2048)
            except OSError:
                continue
            m = json.loads(data)
            if m.get("tok") != tok:
                continue
            if m.get("id") == last_id:
                s.sendto(last_rep, addr)
                continue
            try:
                if m.get("e"):
                    r = eval(m["c"], g)
                else:
                    exec(m["c"], g)
                    r = None
                rep = {"id": m["id"], "ok": 1, "r": r}
            except Exception as e:
                rep = {"id": m["id"], "ok": 0, "err": repr(e)}
            last_id = m.get("id")
            last_rep = json.dumps(rep)
            s.sendto(last_rep, addr)
        except KeyboardInterrupt:
            raise
        except Exception as e:
            _log("srv err %r" % (e,))


_serve()
