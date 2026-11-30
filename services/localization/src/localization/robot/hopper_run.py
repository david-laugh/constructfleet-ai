"""호퍼 사이클 시험 (2026-11-29): 호퍼 뒤 벽 마커 6 을 보며 다가가기 → 몸 낮춰 기어 들어가기 → 15 mm 일어서 작동 → 빠져나오기.

호퍼: 다리 두 개 (안쪽 폭 ~15 cm). 로봇이 정가운데로 지나야 들어간다. 작동부는 입구에서 4~5 cm 안쪽.
마커:
    6  (84 mm)  호퍼 뒤 벽, 호퍼 축 연장선 위, 입구 쪽을 봄. 조향 기준: 마커 면 법선 = 호퍼 축, 중심 = 축 위의 점.
    8, 9 (30 mm) 다리 아래쪽 (45° 기울어짐). 입구가 벽에서 얼마나 앞인지 (wall_to_entrance) 배우는 데만 씀.
11-29 앞 시도: 다리 마커만으로는 입구 38 cm 안에서 시야(가로 ~32°) 밖으로 빠지고, 왼쪽 8 은 거의 옆을 봐서 검출이 약했다.

좌표 (카메라 기준 평면, 위에서 본 것): x 오른쪽, z 앞. 몸 중심 P = (0, -cam_x).
    W = 마커 6 중심,  n = 호퍼 축 (벽 쪽, 마커 법선의 반대),  r = 축의 오른쪽
    d_wall = 몸 중심에서 벽 마커까지 축 방향 거리,  s = d_wall − wall_to_entrance (몸 중심 ~ 입구 선)
    e = 몸 중심의 좌우 어긋남 (+ 오른쪽),  psi = 축 방향 (+ 오른쪽 = 로봇이 왼쪽으로 틀어져 있음)
마커는 멈춘 상태에서만 읽는다 (걷는 동안 몸이 20~30° 흔들림).

단계 (11-29 7회차 뒤 바꿈: 다가가며 계속 고치면 가까워질수록 마커가 시야 밖으로 빠져 값이 튀고 놓침):
    1) 정렬: 마커(벽 + 다리)가 다 보이는 자리(입구에서 align_min 보다 멀리)에서 멈춘 채 고친다.
       방향만 틀리면 돌고, 옆으로 어긋나면 축 위 shift 앞 점으로 비스듬히 갔다가 방향을 맞춘다. 가까우면 후진.
    2) 들어가기: 마커를 찾지 않고 직진 (방향은 펌웨어 자이로). 기본 자세로 입구 crouch_at 앞까지 → 몸 낮춤 →
       crawl_chunk 씩 기어 들어감. 마커가 보이면 남은 거리만 고쳐 쓰고, 안 보이면 계산대로 간다.
    3) 몸 중심이 작동부(입구 안 trigger_in) 아래 → lift (0 mm, hold_s) → 낮춤 → 들어간 만큼 후진 → 0 mm
마커가 안 보이면 멈추지 않고 찾는다: 벽 마커 6 은 좌우로 점점 넓게 돌며 (--scan), 다리 마커는 좌우 ±leg_scan 으로.
줄이 안 맞으면 물러서서 다시 다가가고, 전진이 거절되면 물러서서 다시 한다 (실전용: 전체 시간 한도 --max-s 만 둠).
낮은 자세로 입구 가까이(blind_from 안)에서 벽 마커를 놓치면 (호퍼에 가림): 마지막 s 에서 걸은 거리를 뺀 나머지를 직진.
기록: data/outputs/hopper_run/<시각>/ (사진 + run.json)

실행:  PYTHONPATH=src python -m localization.robot.hopper_run --host 172.30.1.70 [--no-enter]
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from localization.apriltag.detector import TagDetector
from localization.robot.bridge import DATA_DIR
import requests

from localization.camera.mjpeg import _BOUNDARY_RE, MjpegParser
from localization.robot.turn_capture import STREAM, camera_mac, fleet_camera_mac, grab_jpeg

CALIB = Path(__file__).resolve().parents[3] / "data" / "calibrations" / "mechdog-01.json"
LEGS = (8, 9)
CAM = {"url": STREAM}   # 11-30: 핫스팟(HiwonderESP) STA 주소로 바꿀 수 있게 (main 에서 정함)


def grab_frames(n: int, skip: int = 4, every: int = 2, timeout_s: float = 8.0) -> list[bytes]:
    """연결 하나로 JPEG n 장 (앞 skip 장은 버리고, every 장마다 하나). 11-29 5회차: 관측마다 연결을 3번 새로 열었더니
    ESP32 카메라가 자주 'Read timed out' — 연결을 한 번만 연다."""
    out: list[bytes] = []
    with requests.get(CAM["url"], stream=True, timeout=(3, 5)) as r:
        r.raise_for_status()
        m = _BOUNDARY_RE.search(r.headers.get("Content-Type", ""))
        parser = MjpegParser(m.group(1) if m else "123456789000000000000987654321")
        t_end, k = time.time() + timeout_s, 0
        for chunk in r.iter_content(8192):
            for _h, body in parser.feed(chunk):
                if body[:2] == bytes([0xFF, 0xD8]):   # JPEG 시작
                    k += 1
                    if k > skip and (k - skip - 1) % every == 0:
                        out.append(body)
                        if len(out) >= n:
                            return out
            if time.time() > t_end:
                break
    if not out:
        raise TimeoutError("no camera frame")
    return out


def load_K():
    d = json.loads(CALIB.read_text(encoding="utf-8"))
    K = np.array(d["camera_matrix"], float)
    dist = np.array(d.get("distortion_coefficients") or [0, 0, 0, 0, 0], float).reshape(-1)
    return K, dist


def tag_pose(corners, size_m, K, dist):
    """마커 중심 (x, z) 와 마커 법선(카메라 쪽)을 위에서 본 방향의 반대 = 마커 안쪽 방향 [deg, + 오른쪽]."""
    h = size_m / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, np.asarray(corners, np.float32), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    nz = cv2.Rodrigues(rvec)[0][:, 2]
    t = tvec.reshape(3)
    return float(t[0]), float(t[2]), math.degrees(math.atan2(-nz[0], -nz[2]))


def wall_frame(x, z, psi_deg, cam_x, offset=0.0):
    """벽 마커 (x, z, 축 방향) → 몸 중심 기준 d_wall, e, 축 n, 축 위의 벽 점 W.
    offset: 마커가 호퍼 축에서 벽을 따라 옆으로 떨어진 거리 [m] (+ = 로봇에서 볼 때 오른쪽). 11-29: 축 위 자리는
    맵 마커 0 과 겹쳐서 마커 6 을 옆에 붙임 → W 는 마커 중심에서 offset 만큼 축 쪽으로 옮긴 점."""
    n = np.array([math.sin(math.radians(psi_deg)), math.cos(math.radians(psi_deg))])
    r = np.array([n[1], -n[0]])
    W = np.array([x, z]) - offset * r
    P = np.array([0.0, -cam_x])
    return {"d_wall": float((W - P) @ n), "e": float((P - W) @ r), "psi": float(psi_deg), "W": W.tolist(),
            "n": n.tolist()}


def steer_bearing(o, cam_x, lookahead):
    """몸 중심에서 축 위 (몸보다 lookahead 앞) 점까지의 방향 [deg, + 오른쪽]."""
    W, n = np.array(o["W"]), np.array(o["n"])
    P = np.array([0.0, -cam_x])
    A = W - n * max(o["d_wall"] - lookahead, 0.0)
    d = A - P
    return math.degrees(math.atan2(d[0], d[1]))


def main(argv=None, link=None) -> int:
    """link: an already open MechDogMqttLink (live_fleet task) — not closed here."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=None)
    ap.add_argument("--robot-id", default="mechdog-01", help="작업 로봇")
    ap.add_argument("--ap-camera", action="store_true",
                    help="예전 방식: PC Wi-Fi 가 카메라 AP(192.168.5.1)에 붙음. 기본은 핫스팟 STA 주소(robots.json camera.sta)")
    ap.add_argument("--spotter", default=None, help="관찰 로봇 id (예: mechdog-02). 움직이지 않고 카메라만 씀")
    ap.add_argument("--spot-L", type=float, default=0.20, help="관찰자 조향: 축 위 이만큼 앞 점을 향함 [m]")
    ap.add_argument("--spot-max", type=float, default=20.0, help="관찰자 조향: 축에서 최대 각도 [deg]")
    ap.add_argument("--spot-chunk", type=float, default=0.10, help="관찰자로 고치며 걷는 한 번 거리 (기본 자세) [m]")
    ap.add_argument("--spot-tries", type=int, default=6, help="관찰자 축 잡기를 다시 해 보는 최대 횟수 (hint 모드)")
    ap.add_argument("--spotter-policy", choices=("required", "hint"), default="required",
                    help="required: 관찰자가 준비돼야 진입 (출발점에서 대기, 안 되면 멈춤). hint: 예전 방식 (되면 씀)")
    ap.add_argument("--spotter-wait-s", type=float, default=60.0, help="출발점에서 관찰자 준비를 기다리는 최대 시간 [s]")
    ap.add_argument("--spot-max-age", type=float, default=4.0, help="관찰자 값이 이보다 오래되면 안 씀 [s]")
    ap.add_argument("--entry-corrections", type=int, default=2,
                    help="낮추기 직전 좌우가 안 맞을 때 물러났다 다시 걷는 최대 횟수 (넘으면 RECOVERY)")
    ap.add_argument("--gate-back", type=float, default=0.20, help="그때 곧게 물러나는 거리 [m]")
    ap.add_argument("--staging-axial-tol", type=float, default=0.10, help="출발점 A 도착: 축 방향 앞뒤 허용 [m]")
    ap.add_argument("--staging-lat-tol", type=float, default=0.08,
                    help="출발점 A 도착: 좌우 허용 [m] (진입 정렬 허용 --lat-tol 과 별개, 그건 완화하지 않음)")
    ap.add_argument("--wall-m", type=float, default=0.084, help="벽 마커 검은 사각형 [m] (맵 마커 0: 84 mm 실측)")
    ap.add_argument("--wall-offset-guess", type=float, default=0.045,
                    help="다리 마커 둘이 같이 안 보여 못 잴 때 쓰는 벽 마커 옆 거리 [m] (11-29 마커 0 실측 4.5 cm)")
    ap.add_argument("--wall-id", type=int, default=0,
                    help="호퍼 뒤 벽 마커 id (11-29: 맵 마커 0 을 그대로 씀. 축 위 자리가 마커 0 과 겹쳐서)")
    ap.add_argument("--wall-offset", type=float, default=None,
                    help="벽 마커 중심이 호퍼 축에서 벽을 따라 옆으로 떨어진 거리 [m] (+ = 로봇에서 볼 때 오른쪽). "
                         "없으면 두 다리 마커가 같이 보일 때 잰다")
    ap.add_argument("--leg-m", type=float, default=0.030, help="다리 마커 8·9 검은 사각형 [m]")
    ap.add_argument("--leg-gap", type=float, default=None,
                    help="다리 마커 8 ~ 9 간격 [m]. 없으면 두 마커가 같이 보일 때 재서 geometry.json 에 남긴다 "
                         "(11-30 다리 간격을 넓힘 → 11-29 값 0.236 은 안 맞음)")
    ap.add_argument("--fov-deg", type=float, default=32.0, help="카메라 가로 시야 [deg] (fx 551, 320 px)")
    ap.add_argument("--coarse-e", type=float, default=0.08,
                    help="좌우가 이보다 크게 어긋나면 다리 하나 + 벽 축(대략값)으로도 옆으로 붙음 [m]")
    ap.add_argument("--pre-s", type=float, default=0.45, help="들어가기 전 서는 점: 축 위 입구 앞 [m] (몸 중심)")
    ap.add_argument("--hop-tol", type=float, default=0.03,
                    help="(쓰지 않음, 19회차 반복 원인) 출발점 도착은 --staging-axial-tol / --staging-lat-tol")
    ap.add_argument("--max-hops", type=int, default=6, help="A 점으로 다시 가는 최대 횟수")
    ap.add_argument("--side-look", type=float, default=22.0,
                    help="A 점에서 다리를 하나씩 보려고 좌우로 도는 각도 [deg]")
    ap.add_argument("--left-bias", type=float, default=4.0,
                    help="직진하면 오른쪽으로 쏠려서 (11-30 13·14회차 50 cm 에 ~10 cm) 방향을 왼쪽으로 더 트는 각도 [deg]")
    ap.add_argument("--hop-max", type=float, default=0.25, help="A 점으로 한 번에 걷는 최대 거리 [m] (걸을 때마다 다시 잼)")
    ap.add_argument("--hop-angle-max", type=float, default=30.0,
                    help="A 점이 이보다 옆이면 옆으로 옮기지 않고 물러났다가 비스듬히 다시 [deg]")
    ap.add_argument("--back-off", type=float, default=0.20, help="그때 물러나는 거리 [m]")
    ap.add_argument("--back-speed", type=float, default=0.09, help="후진 속도 추정 [m/s]")
    ap.add_argument("--blind-bias", type=float, default=3.0,
                    help="기는 중 마커가 하나도 안 보이면 오른쪽 쏠림 보정으로 왼쪽으로 트는 각도 [deg] (한 조각마다)")
    ap.add_argument("--fresh", action="store_true", help="저장된 호퍼 치수(geometry.json)를 버리고 다시 잰다")
    ap.add_argument("--calib-backs", type=int, default=3,
                    help="다리 간격을 모를 때 두 다리가 같이 보이도록 물러나 보는 횟수 (넘으면 벽 마커 방향으로 정렬)")
    ap.add_argument("--wall-to-entrance", type=float, default=None,
                    help="입구 선이 벽 마커보다 앞인 거리 [m]. 없으면 다리 마커로 잰다")
    ap.add_argument("--need-w2e-by", type=float, default=0.80,
                    help="벽까지 이 거리 안인데 입구 위치를 모르면 멈춤 [m]")
    ap.add_argument("--cam-x", type=float, default=0.12, help="카메라가 몸 중심보다 앞인 거리 [m] (추정값)")
    ap.add_argument("--lookahead", type=float, default=0.25, help="조향 목표점: 축 위 몸보다 앞 [m]")
    ap.add_argument("--step", type=float, default=0.06, help="기본 자세 한 걸음 [m]")
    ap.add_argument("--crawl-step", type=float, default=0.04, help="낮은 자세 한 걸음 [m]")
    ap.add_argument("--max-turn", type=float, default=45.0, help="한 번에 도는 최대 각도 [deg] (펌웨어 한도 90)")
    ap.add_argument("--turn-min", type=float, default=2.0, help="이보다 작은 방향 오차는 돌지 않음 [deg]")
    ap.add_argument("--crouch-at", type=float, default=0.30, help="몸 중심 ~ 입구가 이 거리 안이면 낮춤 [m]")
    ap.add_argument("--lat-tol", type=float, default=0.02,
                    help="낮추기 전 좌우 허용 [m] (11-30 다리 간격 37.8 cm 로 넓힘 → 2 cm)")
    ap.add_argument("--yaw-tol", type=float, default=4.0, help="낮추기 전 방향 허용 [deg]")
    ap.add_argument("--align-min", type=float, default=0.85,
                    help="정렬은 입구에서 이보다 먼 곳에서 (가까우면 다리 마커가 시야 밖) [m]")
    ap.add_argument("--shift", type=float, default=0.15, help="옆으로 비킬 때 축 위 이만큼 앞 점으로 감 [m]")
    ap.add_argument("--chunk-ms", type=int, default=2500, help="직진 한 번의 최대 시간 [ms] (펌웨어 한도 3000)")
    ap.add_argument("--crawl-chunk", type=float, default=0.10, help="기어 들어갈 때 한 번에 가는 거리 [m]")
    ap.add_argument("--max-s", type=float, default=300.0, help="전체 시간 한도 [s]")
    ap.add_argument("--scan", type=float, nargs="+", default=[20, -20, 40, -40, 60, -60, 90, -90],
                    help="벽 마커를 찾을 때 볼 방향 (처음 방향 기준, 차례로) [deg]")
    ap.add_argument("--leg-scan", type=float, default=15.0, help="다리 마커를 찾을 때 좌우로 도는 각도 [deg]")
    ap.add_argument("--blind-from", type=float, default=0.20,
                    help="낮은 자세로 입구 이 거리 안에서 벽 마커를 놓치면 (호퍼에 가림) 남은 거리를 직진 [m]")
    ap.add_argument("--speed", type=float, default=0.09, help="기본 자세 전진 속도 초기값 [m/s] (걸으며 다시 잼)")
    ap.add_argument("--crawl-ratio", type=float, default=0.73, help="−15 mm 걷기 / 기본 걷기 (Member 03 11-11)")
    ap.add_argument("--trigger-in", type=float, default=0.045, help="작동부: 입구에서 안쪽 [m]")
    ap.add_argument("--crouch-mm", type=int, default=-15)
    ap.add_argument("--hold-s", type=float, default=2.0)
    ap.add_argument("--no-enter", action="store_true", help="낮추기 직전에서 멈춤 (들어가지 않음)")
    a = ap.parse_args(argv)

    from localization.robot.mqtt_link import MechDogMqttLink

    from localization.robot.hopper_local import (AssistPolicy, EntryGate, PhaseError, PhaseTracker, SpotterChecks,
                                                 SpotterGate, StagingPolicy, staging_error_from_body)
    from localization.robot.hopper_spotter import Spotter, resolve_camera
    if a.ap_camera:
        want_mac = fleet_camera_mac(a.robot_id)
        if camera_mac() != want_mac:
            print(f"refused: camera {camera_mac()} != {a.robot_id} {want_mac} (PC Wi-Fi 확인)")
            return 2
    else:
        url, inst, mac6 = resolve_camera(a.robot_id)
        if not url:
            print(f"refused: {a.robot_id} 카메라 확인 실패 (mdns {inst}, 기대 MAC 끝 {mac6})")
            return 2
        CAM["url"] = url
        print(f"camera {a.robot_id}: {url} ({inst})", flush=True)
    K, dist = load_K()
    det = TagDetector()
    # 11-30: APRILTAG 모서리 보정은 화면 16 px 정도의 다리 마커(30 mm, 0.8 m)를 놓침 → 다리는 SUBPIX 로 따로 찾음
    det_small = TagDetector(refine="subpix")
    t0 = time.strftime("%Y%m%dT%H%M%S")
    out = DATA_DIR / "outputs" / "hopper_run" / t0
    out.mkdir(parents=True, exist_ok=True)
    log = {"created": t0, "args": vars(a), "steps": []}
    n_obs = [0]
    w2e = [] if a.wall_to_entrance is None else [a.wall_to_entrance]
    off_s: list[float] = []   # 벽 마커 ~ 호퍼 축 옆 거리 측정값 (--wall-offset 없을 때)
    gap_s: list[float] = []   # 다리 마커 8 ~ 9 간격 측정값
    # 11-30: 다리 간격을 넓혀 가까이서는 두 다리가 같이 안 보임 → 멀리서 한 번 잰 치수를 남겨 두고 다음 시도에 다시 씀
    geo_path = DATA_DIR / "outputs" / "hopper_run" / "geometry.json"
    if geo_path.exists() and not a.fresh:
        g = json.loads(geo_path.read_text(encoding="utf-8"))
        gap_s += g.get("gap_s", [])[-9:]
        if a.wall_offset is None:
            off_s += g.get("off_s", [])[-9:]
        if a.wall_to_entrance is None:
            w2e += g.get("w2e", [])[-9:]
        print(f"geometry.json: gap {np.median(gap_s) if gap_s else None}, off {np.median(off_s) if off_s else None}, "
              f"w2e {np.median(w2e) if w2e else None}", flush=True)

    def save_geo():
        geo_path.write_text(json.dumps({"saved": time.strftime("%Y%m%dT%H%M%S"), "gap_s": gap_s[-20:],
                                        "off_s": off_s[-20:], "w2e": w2e[-30:]}, indent=1), encoding="utf-8")
    speed = {"stand": a.speed, "crouch": a.speed * a.crawl_ratio}

    def note(kind, **kw):
        kw = {"kind": kind, "t": round(time.time(), 2), **kw}
        log["steps"].append(kw)
        short = {k: (round(v, 3) if isinstance(v, float) else v) for k, v in kw.items() if k not in ("t", "W", "n")}
        print(json.dumps(short, ensure_ascii=False), flush=True)

    def observe(frames=3):
        time.sleep(0.6)
        wall, legs = [], {k: [] for k in LEGS}
        name = ""
        got = 0
        for jpg in grab_retry(frames):
            got += 1
            n_obs[0] += 1
            name = f"{n_obs[0]:03d}.jpg"
            (out / name).write_bytes(jpg)
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            fd = det.detect(img)
            fs = det_small.detect(img)
            big = {d.marker_id: d for d in fd.detections + fd.unregistered}
            small = {d.marker_id: d for d in fs.detections + fs.unregistered}
            d = big.get(a.wall_id) or small.get(a.wall_id)
            if d is not None:
                p = tag_pose(d.corners, a.wall_m, K, dist)
                if p:
                    wall.append(p)
            for k in legs:
                d = small.get(k) or big.get(k)
                if d is not None:
                    p = tag_pose(d.corners, a.leg_m, K, dist)
                    if p:
                        legs[k].append(p)
        res = {"photo": name, "frames": got, "seen": {a.wall_id: len(wall), **{k: len(v) for k, v in legs.items()}}}
        # 다리 마커가 화면에서 보이는 방향 [deg, + 오른쪽] (간격 잴 때 두 다리를 한 화면에 넣으려고 돌 각도에 씀)
        res["leg_bearing"] = {k: round(math.degrees(math.atan2(*np.median(np.array(v), axis=0)[:2])), 1)
                              for k, v in legs.items() if v}
        res["legs"] = {k: [round(float(c), 4) for c in np.median(np.array(v), axis=0)[:2]] for k, v in legs.items() if v}
        if not wall:
            return res
        x, z, psi = np.median(np.array(wall), axis=0)
        T = np.array([x, z])
        res["T"] = [float(x), float(z)]
        leg = {k: np.median(np.array(v), axis=0)[:2] for k, v in legs.items() if v}
        n_tag = np.array([math.sin(math.radians(psi)), math.cos(math.radians(psi))])
        r_tag = np.array([n_tag[1], -n_tag[0]])
        if len(leg) == 2:
            # 두 다리 마커가 같이 보이면: 벽 마커 ~ 호퍼 축 옆 거리, 다리 간격을 잰다
            M2 = (leg[LEGS[0]] + leg[LEGS[1]]) / 2
            if a.wall_offset is None:
                off_s.append(float((T - M2) @ r_tag))
            gap_s.append(float((leg[LEGS[1]] - leg[LEGS[0]]) @ r_tag))
            res["gap_cm"] = round(gap_s[-1] * 100, 1)
        off = a.wall_offset if a.wall_offset is not None else (float(np.median(off_s)) if off_s else a.wall_offset_guess)
        # 입구 가운데 M: 다리 둘 → 가운데, 하나 → 배운 다리 간격의 반만큼 옆 (왼쪽 8 은 오른쪽으로, 9 는 왼쪽으로)
        M = None
        if len(leg) == 2:
            M = (leg[LEGS[0]] + leg[LEGS[1]]) / 2
        elif len(leg) == 1:   # 한쪽 다리만: 잰 간격의 반만큼 옆 (간격을 아직 모르면 M 없음 → 벽 마커 방향만)
            k = next(iter(leg))
            gap = float(np.median(gap_s)) if gap_s else a.leg_gap
            if gap is not None:
                M = leg[k] + (1 if k == LEGS[0] else -1) * gap / 2 * r_tag
        if M is not None:
            res["M_est"] = [float(M[0]), float(M[1])]
        axis_src = "tag_yaw"
        if M is not None:
            # 11-29 4회차: 1 m 밖 마커 하나의 방향값은 1~2° 흔들려 좌우가 수 cm 틀어짐 →
            # 축 방향 = 입구 가운데 M 과 벽 위 축 점 W 를 이은 선 (두 점 거리 ~50 cm, 위치만 씀)
            W0 = T - off * r_tag
            if np.linalg.norm(W0 - M) > 0.2:
                n_pos = (W0 - M) / np.linalg.norm(W0 - M)
                psi = math.degrees(math.atan2(n_pos[0], n_pos[1]))
                axis_src = "legs+wall" if len(leg) == 2 else f"leg{next(iter(leg))}+wall"
        f = wall_frame(x, z, psi, a.cam_x, off)
        res.update(f, wall_offset=off, offset_learned=len(off_s), axis=axis_src)
        if a.wall_to_entrance is None:          # 다리 마커가 같이 보이면 입구 ~ 벽 거리를 잰다
            for k, v in legs.items():
                if v:
                    lx, lz, _ = np.median(np.array(v), axis=0)
                    w2e.append(float((np.array(f["W"]) - np.array([lx, lz])) @ np.array(f["n"])))
        if w2e:
            res["w2e"] = float(np.median(w2e))
            res["s"] = f["d_wall"] - res["w2e"]
        if leg:
            save_geo()
        return res

    def grab_retry(frames=3, tries=4):
        """카메라가 잠깐 끊겨도 (11-29 3회차: Read timed out 으로 스크립트가 죽음) 몇 번 다시 받는다. 실패하면 빈 목록."""
        for k in range(tries):
            try:
                return grab_frames(frames)
            except Exception as e:  # noqa: BLE001
                note("camera_retry", n=k + 1, err=str(e)[:80])
                time.sleep(1.5)
        return []

    def turn(deg):
        """펌웨어는 한 번에 90° 까지만 받고 80~90° 는 시간 초과가 나서 (11-29 3회차) max_turn 씩 나눠 돈다."""
        if abs(deg) < a.turn_min:
            return None
        r = None
        left = deg
        while abs(left) >= 1.0:
            d = max(-a.max_turn, min(a.max_turn, left))
            r = link.turn_right(abs(d)) if d > 0 else link.turn_left(abs(d))
            note("turn", want=d, status=f"{r.status}/{r.reason}", yaw=r.yaw_deg)
            if r.status not in ("completed", "stopped"):
                break
            left -= d
        return r

    def forward(dist_m, v):
        """펌웨어는 한 번에 3000 ms 까지만 받음 (11-30 10회차: 3245 ms 가 거절됨) → chunk_ms 씩 나눠 보낸다."""
        left_ms = int(max(250, dist_m / v * 1000))
        r = None
        while left_ms > 120:
            ms = int(max(250, min(a.chunk_ms, left_ms)))
            r = link.move_forward(50, ms)
            note("forward", want_m=round(ms * v / 1000, 3), ms=ms, status=f"{r.status}/{r.reason}", run_ms=r.run_ms,
                 sonar=[r.sonar_cm_before, r.sonar_cm_after])
            if r.status != "completed":
                break
            left_ms -= ms
        return r

    def back(ms_total):
        while ms_total > 150:
            b = link.move_backward(50, int(min(1000, ms_total)))
            note("backward", status=f"{b.status}/{b.reason}", run_ms=b.run_ms)
            if b.status not in ("completed", "stopped"):
                break
            ms_total -= max(b.run_ms or 0, 200)
            time.sleep(0.4)

    own_link = link is None
    link = link or MechDogMqttLink(host=a.host, robot_id=a.robot_id)
    try:
        t = link.wait_telemetry(5.0)
        if t.get("gait_state") != "ready":
            note("gait_on", state=link.gait_on())
            time.sleep(1.5)
            note("calibrate", r=link.calibrate_gyro(1500).get("status"))
        link.set_posture(0, 600)
        mode, last, in_ms = "stand", None, 0
        t_end = time.time() + a.max_s

        # ---- 관찰자 (11-30 B′): 작업 로봇 뒤에 멈춘 로봇의 카메라로 좌우 어긋남 e 를 재서 조향에 씀.
        #      방향은 작업 로봇 자이로 (정렬 끝에서 축 방향 yaw 를 기억), 자이로 기준이 틀린 만큼은 e 변화로 bias 를 배움.
        # 관찰자는 힌트다 (사용자 11-30: "2호기에서도 힌트를 줄 수 있으면 같이 써라"): 준비가 안 돼도 멈추지 않고
        # 작업 로봇은 혼자 하던 대로 진행, 관찰자 축은 걸음마다 다시 잡아 보고 잡히면 그때부터 같이 쓴다.
        # 11-30 (2판 후속): 단계 기록 + 반복 방지. 단계는 앞으로만 가고, 오류 단계는 이번 실행의 끝 (코디네이터가 판단).
        phase = PhaseTracker()

        def phase_go(p, why=""):
            try:
                phase.go(p, why)
            except PhaseError as e:
                note("phase_refused", want=p, why=str(e))
                return False
            note("phase", phase=phase.phase, why=why)
            return True

        coop = bool(a.spotter) and a.spotter_policy == "required"
        staging = StagingPolicy(axial_tol=a.staging_axial_tol, lateral_tol=a.staging_lat_tol,
                                hop_angle_max=a.hop_angle_max, hop_max_m=a.hop_max, max_steps=a.max_hops)
        spot = None
        slink = None
        spot_state = {"axis_yaw": None, "bias": 0.0, "last": None, "tries": 0}
        if a.spotter:
            try:
                spot = Spotter(a.spotter, a.robot_id, wall_id=a.wall_id, wall_m=a.wall_m, leg_m=a.leg_m, out_dir=out)
                ok, inst = spot.check_identity()
                spot.start_stream()           # 연결 유지, 최신 사진만 (localization.camera.latest)
            except Exception as e:  # noqa: BLE001
                spot, ok, inst = None, False, str(e)[:60]
            spot_state["id_ok"] = ok
            note("spotter", robot=a.spotter, camera=inst, ok=ok, policy=a.spotter_policy)
            try:                              # 관찰 로봇 원격 측정만 읽음 (명령 안 보냄)
                slink = MechDogMqttLink(host=a.host, robot_id=a.spotter)
            except Exception as e:  # noqa: BLE001
                note("warn", why=f"관찰 로봇 MQTT 연결 실패: {str(e)[:60]}")
            if coop and spot is None:
                phase_go("SPOTTER_UNAVAILABLE", f"관찰자 {a.spotter} 카메라 없음 ({inst})")
                note("fail", why=f"관찰자 {a.spotter} 를 쓸 수 없음 — 움직이지 않음")
                return 6

        def spot_ready():
            """관찰자 축이 아직 없으면 한 번 잡아 본다 (매 걸음, 최대 spot_tries 번)."""
            if spot is None:
                return False
            if spot.axis:
                return True
            if not w2e or spot_state["tries"] >= a.spot_tries:
                return False
            spot_state["tries"] += 1
            if not spot_state.get("id_ok"):
                ok, inst = spot.check_identity()
                spot_state["id_ok"] = ok
                note("spotter", robot=a.spotter, camera=inst, ok=ok, n=spot_state["tries"])
                if not ok:
                    return False
            off0 = a.wall_offset if a.wall_offset is not None else (float(np.median(off_s)) if off_s else a.wall_offset_guess)
            c = spot.calibrate(off0, float(np.median(w2e)), float(np.median(gap_s)) if gap_s else a.leg_gap, frames=6)
            note("spotter_calibrate", n=spot_state["tries"], **c)
            return bool(c.get("ok"))

        def yaw_now():
            try:
                return float(link.get_status()["yaw_deg"])
            except Exception:  # noqa: BLE001
                return None

        def spot_steer(s_now, why, obs=None):
            """관찰자가 잰 e 로 축 위 spot_L 앞 점을 향해 돈다. 실패하면 False (호출한 쪽이 정책에 따라 처리).
            obs: 이미 받은 RelativeObservation (없으면 여기서 잰다)."""
            if spot_state["axis_yaw"] is None or (obs is None and not spot_ready()):
                return False
            if obs is None:
                obs = spot.observe(s_now)
            m = dict(obs.extra or {})
            y = yaw_now()
            if not obs.valid or y is None:
                note("spot", why=why, ok=False, reason=obs.reason or m.get("why"), bearing=m.get("bearing_deg"))
                return False
            h_gyro = -(y - spot_state["axis_yaw"])          # 축 기준 방향 (+ 오른쪽), 자이로 yaw 는 + 왼쪽
            last = spot_state["last"]
            if last is not None and s_now is not None:
                moved = last["s"] - s_now
                if 0.05 < moved < 0.4:
                    h_obs = math.degrees(math.asin(max(-0.9, min(0.9, (m["e"] - last["e"]) / moved))))
                    b_new = h_obs - last["h_gyro_after"]
                    spot_state["bias"] = max(-10.0, min(10.0, 0.5 * spot_state["bias"] + 0.5 * b_new))
            h = h_gyro + spot_state["bias"]
            target = -math.degrees(math.atan2(m["e"], a.spot_L))
            target = max(-a.spot_max, min(a.spot_max, target))
            cmd = target - h
            spot_state["h"] = h
            note("spot", why=why, ok=True, e_cm=m["e_cm"], heading=round(h, 1), bias=round(spot_state["bias"], 1),
                 target=round(target, 1), turn=round(cmd, 1), bearing=m["bearing_deg"], d_axis_cm=m["d_axis_cm"],
                 d_width_cm=m.get("d_width_cm"), conf=obs.confidence, s_cm=round(s_now * 100, 1), n_ok=m["n_ok"])
            if abs(cmd) >= a.turn_min:
                turn(cmd)
            y2 = yaw_now()
            spot_state["last"] = {"s": s_now, "e": m["e"],
                                  "h_gyro_after": -(y2 - spot_state["axis_yaw"]) if y2 is not None else h_gyro}
            return True

        def wait_camera():
            """카메라가 끊기면 (11-29 4회차: 몇 분 끊긴 동안 화면 없이 계속 돌았음) 움직이지 않고 다시 붙을 때까지 기다린다."""
            note("camera_wait", why="카메라 화면을 못 받음 — 제자리에서 기다림")
            t0 = time.time()
            while time.time() < t_end:
                try:
                    grab_jpeg(CAM["url"], skip=1)
                    note("camera_back", after_s=round(time.time() - t0, 1))
                    return
                except Exception:  # noqa: BLE001
                    time.sleep(2.0)

        def search(why):
            """벽 마커를 찾을 때까지 좌우로 점점 넓게 돈다. 한 바퀴 다 봐도 없으면 조금 물러나서 다시."""
            note("search", why=why)
            for rnd in range(3):
                pos = 0.0
                for target in a.scan:
                    turn_any(target - pos)
                    pos = target
                    o = observe(); note("observe", **o)
                    while o.get("frames") == 0 and time.time() < t_end:
                        wait_camera()
                        o = observe(); note("observe", **o)
                    if "d_wall" in o:
                        return o
                turn_any(-pos)
                back(1000)
            o = observe(); note("observe", **o)
            return o

        def turn_any(deg):
            if abs(deg) >= 1.0:
                saved, a.turn_min = a.turn_min, 1.0
                try:
                    turn(deg)
                finally:
                    a.turn_min = saved

        def look_legs():
            """입구 위치(다리 마커)를 모를 때: 좌우로 조금 돌아 다리 마커를 찾고, 그래도 없으면 물러나서 넓게 본다."""
            note("search", why="입구 위치를 모름 — 다리 마커 찾기")
            for d in (a.leg_scan, -2 * a.leg_scan, a.leg_scan):
                turn_any(d)
                o = observe(); note("observe", **o)
                if w2e:
                    return o
            back(1500)
            o = observe(); note("observe", **o)
            return o

        o = observe()
        note("observe", **o)

        calib = {"backs": 0}

        def gap_known():
            return bool(gap_s) or a.leg_gap is not None

        def full(o):
            """정렬에 쓸 만한 관측: 벽 마커 + 입구 거리 + 입구 가운데 M (다리 둘, 또는 하나 + 잰 간격)."""
            return "d_wall" in o and o.get("s") is not None and "M_est" in o

        sides_q = ["none"]

        def measure_sides():
            """좌우로 side_look° 씩 돌아 다리를 하나씩 보고, 몸 기준 (원점 몸 중심, z = 지금 방향) 입구 가운데 M 을 돌려준다."""
            pts = {}
            sides_q[0] = "none"
            for th in (-a.side_look, a.side_look):
                turn_any(th)
                o2 = observe(); note("observe_side", look=th, **o2)
                t = math.radians(th)
                for k, (x, z) in (o2.get("legs") or {}).items():
                    zz = z + a.cam_x
                    pts.setdefault(k, []).append((x * math.cos(t) + zz * math.sin(t), -x * math.sin(t) + zz * math.cos(t)))
                turn_any(-th)
            gap = float(np.median(gap_s)) if gap_s else a.leg_gap
            L = {k: np.mean(np.array(v), axis=0) for k, v in pts.items()}
            if len(L) == 2:
                M = (L[LEGS[0]] + L[LEGS[1]]) / 2
            elif LEGS[1] in L and gap is not None:
                M = L[LEGS[1]] - np.array([gap / 2, 0.0])
            elif LEGS[0] in L and gap is not None:
                M = L[LEGS[0]] + np.array([gap / 2, 0.0])
            else:
                return None
            sides_q[0] = "both_legs" if len(L) == 2 else "one_leg"
            note("sides", legs=list(L), M_x_cm=round(M[0] * 100, 1), M_z_cm=round(M[1] * 100, 1),
                 gap_seen_cm=round(float(L[LEGS[1]][0] - L[LEGS[0]][0]) * 100, 1) if len(L) == 2 else None)
            return M

        # ---- 1) 정렬: 마커가 다 보이는 자리에서 멈춘 채로 고친다 (11-29 7회차: 다가가며 고치니 마커가 하나씩
        #         화면 밖으로 빠져 값이 튀고, 15° 씩 잘못 돌다 마커를 놓쳤다 → 정렬은 멀리서, 들어가기는 직진)
        aligned = False
        hops = [0]
        while time.time() < t_end:
            if o.get("frames") == 0:
                wait_camera()
                o = observe(); note("observe", **o)
                continue
            if not full(o) and "d_wall" in o and o.get("s") is not None and not gap_known():
                # 다리 하나만 보이고 간격을 모름: 두 다리가 같이 들어오게 물러나서 한 번 잰다 (그 뒤엔 하나로 충분)
                calib["backs"] += 1
                lb = o.get("leg_bearing") or {}
                half = a.fov_deg / 2 - 3.0     # 보이는 다리를 화면 가장자리 안쪽 3° 에 두면 반대 다리가 들어올 자리가 남음
                tb = 0.0
                if len(lb) == 1:
                    k, b = next(iter(lb.items()))
                    tb = b + half if k == LEGS[0] else b - half
                if calib["backs"] <= a.calib_backs and abs(tb) >= 2.0 and not calib.get("turned"):
                    calib["turned"] = True
                    note("calibrate_gap", why="다리 간격을 모름 — 두 다리가 한 화면에 들게 돌기", turn=tb, n=calib["backs"])
                    turn_any(tb)
                elif calib["backs"] <= a.calib_backs:
                    calib["turned"] = False
                    note("calibrate_gap", why="다리 간격을 모름 — 두 다리가 같이 보이게 물러남", n=calib["backs"])
                    back(1000)
                o = observe(); note("observe", **o)
                continue
            if not full(o):
                if o.get("s") is not None and o["s"] < a.align_min:
                    note("retry", why="너무 가까워 다리 마커가 안 보임 — 축 방향으로 돌고 후진", turn=o["psi"])
                    turn(o["psi"])          # 비스듬히 물러나면 옆으로 밀림 (11회차)
                    back(1000)
                elif "d_wall" in o and o.get("s") is None:
                    o = look_legs(); continue
                elif "d_wall" in o and len(o.get("leg_bearing") or {}) == 1 and not calib.get("fit_turned"):
                    # 다리 하나만 보임: 보이는 다리를 화면 가장자리 쪽으로 돌려 반대 다리를 화면에 넣는다
                    k, b = next(iter(o["leg_bearing"].items()))
                    half = a.fov_deg / 2 - 3.0
                    tb = b + half if k == LEGS[0] else b - half
                    calib["fit_turned"] = True
                    note("retry", why="다리 하나만 보임 — 두 다리가 한 화면에 들게 돌기", turn=tb)
                    turn_any(tb if abs(tb) >= 2 else (3.0 if tb >= 0 else -3.0))
                elif "d_wall" in o and len(o.get("leg_bearing") or {}) == 1:
                    calib["fit_turned"] = False
                    note("retry", why="돌아도 두 다리가 같이 안 보임 — 후진해서 넓게 봄")
                    back(1000)
                elif "d_wall" in o:
                    # 11-29 8회차: 여기서 후진만 했더니 방향이 틀어진 채로 계속 물러남 → 입구 쪽으로 돌아서 다리를 화면에 넣는다
                    if o.get("M_est"):
                        b = math.degrees(math.atan2(o["M_est"][0], o["M_est"][1] + a.cam_x))
                        note("retry", why="다리 마커가 다 안 보임 — 입구 쪽으로 돌기", turn=b)
                        turn_any(b if abs(b) >= 3 else (8.0 if b >= 0 else -8.0))
                    elif o["s"] > a.align_min + 0.30:
                        # 다리가 하나도 안 보이고 멀다: 벽 위 축 점 W 쪽으로 곧장 다가간다 (11-30 15회차: 마커 0 방향값으로
                        # 47° 틀었다가 마커를 놓침 → 멀 땐 W 를 화면 가운데 두고 걷기만)
                        W = np.array(o["W"])
                        b = math.degrees(math.atan2(W[0], W[1] + a.cam_x))
                        go_m = min(0.40, o["s"] - a.align_min)
                        note("retry", why="다리 마커가 안 보임, 멀리 있음 — 벽 축 점 쪽으로 다가감", turn=b, go_cm=go_m * 100)
                        turn(b)
                        forward(go_m, speed["stand"])
                    else:
                        b = o["psi"]
                        note("retry", why="다리 마커가 안 보임 — 축 방향으로 돌기", turn=b)
                        turn_any(b if abs(b) >= 3 else (8.0 if b >= 0 else -8.0))
                else:
                    o = search("벽 마커가 안 보임"); continue
                o = observe(); note("observe", **o)
                continue
            # 11-30 12회차: 몸 위치의 e 는 축 방향을 1.3 m 지렛대로 늘려 써서 틀림 → 축 위 입구 앞 pre_s 점 A 로 간다.
            # 11-30 16회차: A 까지 52 cm 를 한 번에 걸으니 오른쪽으로 18 cm 쏠렸고, A 에서 23° 틀어 비스듬히 들어가
            # 다리 사이는 지났지만 가운데가 아니라 호퍼가 작동 안 함 → hop_max 씩 나눠 걷고, 걸을 때마다 축 방향으로
            # 돌아서서 다리를 다시 재고 (좌우 보기), A 와 hop_tol 안이 될 때까지 옆으로도 옮긴다. 들어갈 땐 축과 나란히.
            # 몸 기준 좌표: 원점 = 몸 중심, z = 지금 몸 방향
            # 11-30 19회차: A 까지 7.3 cm (거의 옆 방향) 인데 "직선거리 3 cm" 기준으로 미도착 → 몸 기준 방향 −88° →
            # 20 cm 물러남 → 다리 하나만 보여 측정이 나빠짐 → 5 번 반복. 진행 여부 검사도 없었고, 횟수를 넘기면
            # 그 자리에서 진입했다. → StagingPolicy (hopper_local): 앞뒤/좌우 분리 허용, 히스테리시스, 물러나기 1 번,
            # 진행 없음·같은 명령 반복·관측 상실은 RECOVERY_REQUIRED 로 끝냄 (몰래 진입하지 않음).
            Mb = np.array(o["M_est"]) + np.array([0.0, a.cam_x])
            nb = np.array(o["n"])
            q = "both_legs" if o.get("axis") == "legs+wall" else "one_leg"
            turned_axis = False
            if phase.phase is None:
                phase_go("HOPPER_DETECTED", f"axis {o.get('axis')}")
                if spot is not None:
                    phase_go("SPOTTER_ASSIGNED", a.spotter)
                phase_go("STAGING_APPROACH", "출발점 A 로")
            rec = None
            while time.time() < t_end:
                se = staging_error_from_body(Mb, nb, a.pre_s, q)
                dec = staging.decide(se)
                note("check", M_x_cm=round(Mb[0] * 100, 1), M_z_cm=round(Mb[1] * 100, 1),
                     psi=round(math.degrees(math.atan2(nb[0], nb[1])), 1), to_A_cm=round(se.dist_m * 100, 1),
                     axial_cm=round(se.axial_m * 100, 1), lateral_cm=round(se.lateral_m * 100, 1), quality=q,
                     decision=dec.action, reason=dec.reason, hops=staging.steps)
                if dec.action == "accept":
                    break
                if dec.action == "recovery":
                    rec = dec
                    break
                if dec.action == "remeasure":
                    m2 = measure_sides()
                    if m2 is None:
                        q = "none"
                    else:
                        Mb, nb, q = m2, np.array([0.0, 1.0]), sides_q[0]
                    continue
                if dec.action == "back_off":
                    # 17회차: A 근처에서 크게 돌아 옆으로 옮기면 더 어긋남 → 축 따라 물러났다가 얕은 각도로 (1 번만)
                    note("back_off", why="A 가 옆에 있음 — 물러났다가 비스듬히 다시 (1 번만)",
                         bearing=dec.params.get("bearing"), back_cm=round(a.back_off * 100, 1))
                    back(a.back_off / a.back_speed * 1000)
                    o = observe(); note("observe", **o)
                    if full(o) and o.get("axis") == "legs+wall":
                        Mb, nb, q = np.array(o["M_est"]) + np.array([0.0, a.cam_x]), np.array(o["n"]), "both_legs"
                    else:
                        m2 = measure_sides()
                        if m2 is None:
                            Mb, q = Mb + np.array([0.0, a.back_off]), "none"
                        else:
                            Mb, nb, q = m2, np.array([0.0, 1.0]), sides_q[0]
                    continue
                b, go_m, then = dec.params["bearing"], dec.params["go_m"], dec.params["then"]
                note("hop", go_cm=round(go_m * 100, 1), turn=b, then=then)
                turn(b)
                forward(go_m, speed["stand"])
                turn(then)                       # 축 방향으로 돌아섬 (다음에 다시 재므로 쏠림 보정은 안 넣음)
                turned_axis = True
                o = observe(); note("observe", **o)
                if full(o) and o.get("axis") == "legs+wall":
                    Mb, nb, q = np.array(o["M_est"]) + np.array([0.0, a.cam_x]), np.array(o["n"]), "both_legs"
                else:
                    m2 = measure_sides()
                    if m2 is None:
                        q = "none"               # 예전: "지금 자리에서 들어감" → 이제는 다시 재고, 안 되면 RECOVERY
                    else:
                        Mb, nb, q = m2, np.array([0.0, 1.0]), sides_q[0]
            if rec is not None or not staging.accepted:
                why = rec.reason if rec is not None else "time"
                phase_go("RECOVERY_REQUIRED", f"staging: {why}")
                note("fail", why=f"출발점 정렬 실패 ({why}) — 진입하지 않고 멈춤",
                     **({k: v for k, v in rec.params.items()} if rec is not None else {}))
                return 7
            if not turned_axis:
                turn(math.degrees(math.atan2(nb[0], nb[1])))
            aligned = True
            spot_state["axis_yaw"] = yaw_now()     # 지금 몸 방향 = 축 (작업 로봇 추정) → 관찰자 조향의 자이로 기준
            o["s"] = float(Mb[1]) if 0.15 < Mb[1] < a.pre_s + 0.4 else a.pre_s
            o["legs"] = {}                        # 들어가기 전 좌우 보기를 다시 하게 함
            break
        if not aligned:
            note("fail", why=f"{a.max_s:.0f} s 안에 줄을 맞추지 못함")
            return 5
        if a.no_enter:
            note("done", what="줄 맞추기까지 (--no-enter)")
            return 0

        # ---- 2) 들어가기: 방향은 펌웨어 자이로가 지키고, 마커는 찾지 않는다 (보이면 남은 거리만 고쳐 씀)
        def aim_legs(o, why):
            """11-30 13회차: A 점에서 오른쪽 다리 9 가 13° 에 보였는데 (가운데보다 8 cm 오른쪽) 벽 마커가 화면 끝에
            걸려 그냥 직진함 → 다리 마커가 하나라도 보이면 입구 가운데 M 을 바로 잡고 작동부 쪽으로 방향을 고친다.
            몸이 이미 축 방향이라 보고 (A 점에서 돌아섬) 다리 ± 간격/2 를 카메라 x 축으로 옮김."""
            lg = o.get("legs") or {}
            gap = float(np.median(gap_s)) if gap_s else a.leg_gap
            if not lg or gap is None:
                return None
            if len(lg) == 2:
                M = (np.array(lg[LEGS[0]]) + np.array(lg[LEGS[1]])) / 2
            elif LEGS[1] in lg:
                M = np.array(lg[LEGS[1]]) - np.array([gap / 2, 0.0])
            else:
                M = np.array(lg[LEGS[0]]) + np.array([gap / 2, 0.0])
            b = math.degrees(math.atan2(M[0], M[1] + a.trigger_in + a.cam_x)) - a.left_bias
            note("aim", why=why, legs=list(lg), M_x_cm=round(M[0] * 100, 1), M_z_cm=round(M[1] * 100, 1), turn=round(b, 1))
            turn(b)
            return float(M[1] + a.cam_x)          # 몸 중심 ~ 입구 거리 (대략)

        def look_sides(why):
            """11-30 14회차: A 점(입구 45 cm 앞)에서는 두 다리가 ±30° 라 시야(±16°) 밖 → 좌우로 side_look° 씩 돌아
            다리를 하나씩 보고, 돈 각도만큼 돌려 축 방향 몸 기준 좌표로 모은 뒤 가운데 M 쪽(작동부)으로 방향을 고친다.
            몸 기준: 원점 = 몸 중심, z = 지금 몸 방향 (A 점에서 축으로 돌아선 방향)."""
            pts = {}
            for th in (-a.side_look, a.side_look):
                turn_any(th)
                o = observe(); note("observe_side", look=th, **o)
                t = math.radians(th)
                for k, (x, z) in (o.get("legs") or {}).items():
                    zz = z + a.cam_x
                    pts.setdefault(k, []).append((x * math.cos(t) + zz * math.sin(t), -x * math.sin(t) + zz * math.cos(t)))
                turn_any(-th)
            gap = float(np.median(gap_s)) if gap_s else a.leg_gap
            L = {k: np.mean(np.array(v), axis=0) for k, v in pts.items()}
            if len(L) == 2:
                M = (L[LEGS[0]] + L[LEGS[1]]) / 2
            elif LEGS[1] in L and gap is not None:
                M = L[LEGS[1]] - np.array([gap / 2, 0.0])
            elif LEGS[0] in L and gap is not None:
                M = L[LEGS[0]] + np.array([gap / 2, 0.0])
            else:
                note("aim", why=why, legs=[], turn=0)
                return None
            b = math.degrees(math.atan2(M[0], M[1] + a.trigger_in)) - a.left_bias
            note("aim", why=why, legs=list(L), M_x_cm=round(M[0] * 100, 1), M_z_cm=round(M[1] * 100, 1), turn=round(b, 1),
                 gap_seen_cm=round(float(L[LEGS[1]][0] - L[LEGS[0]][0]) * 100, 1) if len(L) == 2 else None)
            turn(b)
            return float(M[1])

        def aim_wall(o, why):
            """11-30 15회차: 기는 동안 방향이 계속 오른쪽으로 틀어짐 (다리 마커는 시야 밖, 마커 0 은 보임) →
            벽 위 축 점 W0 (마커 0 에서 옆으로 off, 몸이 축 방향이라 보고 카메라 x 로 옮김) 이 정면에 오게 돈다.
            마커 방향값은 안 씀 (위치만). W0 로 가면 입구 쪽 좌우 오차도 벽까지 남은 비율만큼 줄어듦."""
            if "T" not in o:
                return False
            off = o.get("wall_offset", 0.0)
            wx, wz = o["T"][0] - off, o["T"][1] + a.cam_x
            b = math.degrees(math.atan2(wx, wz)) - a.left_bias * 0.5
            note("aim", why=why, by="wall", W_x_cm=round(wx * 100, 1), turn=round(b, 1))
            turn(b)
            return True

        def go(dist_m, mode):
            """dist_m 를 chunk 씩 직진. 반환 (실제 걸은 ms, 마지막 결과)."""
            ms_all, r = 0, None
            left = dist_m
            while left > 0.01:
                d = min(left, speed[mode] * a.chunk_ms / 1000)
                r = forward(d, speed[mode])
                ms_all += r.run_ms or 0
                if r.status != "completed" and not (r.status == "stopped" and r.reason == "budget"
                                                    and (r.run_ms or 0) > 300):
                    break
                left -= speed[mode] * (r.run_ms or 0) / 1000
            return ms_all, r

        assist = AssistPolicy(mode="cooperative" if coop else "solo", max_obs_age_s=a.spot_max_age,
                              blind_from_m=a.blind_from, max_blind_steps=1)

        def link_ok(lk):
            try:
                return lk is not None and lk.get_status() is not None
            except Exception:  # noqa: BLE001
                return False

        def battery_state():
            try:
                mv = link.get_status().get("battery_mv")
            except Exception:  # noqa: BLE001
                return "unknown"
            return "unknown" if mv is None else ("low" if mv < 6800 else "ok")   # 기준은 아직 정하지 않음 (null)

        def spotter_gate(s_now):
            """출발점에서 관찰자 준비 확인 (작업 로봇이 출발점에 있어야 다리를 가리지 않음, 11-30 가시성 계산)."""
            gate = SpotterGate(max_obs_age_s=a.spot_max_age)
            t0, bad = time.time(), ["not checked"]
            while time.time() - t0 < a.spotter_wait_s and time.time() < t_end:
                if not spot.axis:
                    off0 = a.wall_offset if a.wall_offset is not None else (
                        float(np.median(off_s)) if off_s else a.wall_offset_guess)
                    c = spot.calibrate(off0, float(np.median(w2e)), float(np.median(gap_s)) if gap_s else a.leg_gap,
                                       frames=4)
                    note("spotter_calibrate", **c)
                obs = spot.observe(s_now) if spot.axis else None
                st = spot.stream.stats() if getattr(spot, "stream", None) else {}
                ck = SpotterChecks(camera_fps=st.get("fps"), newest_age_s=st.get("newest_age_s"),
                                   axis_ok=bool(spot.axis), worker_seen=bool(obs and obs.valid),
                                   relative_ok=bool(obs and obs.valid and obs.lateral_m is not None),
                                   obs_age_s=None if obs is None else round(obs.age(time.perf_counter()), 2),
                                   worker_link_ok=link_ok(link), spotter_link_ok=link_ok(slink),
                                   battery=battery_state())
                ok, bad = gate.ready(ck)
                note("spotter_gate", ok=ok, bad=bad, fps=ck.camera_fps, axis=spot.axis.get("src") if spot.axis else None,
                     e_cm=None if not (obs and obs.valid) else round(obs.lateral_m * 100, 1), battery=ck.battery)
                if ok:
                    return True, obs
                time.sleep(1.0)
            return False, bad

        def steer_walk(s_from, s_to, why):
            """관찰자 값으로 spot_chunk 씩 걷기 (협동 모드). 반환 (걸은 ms, 지금 s, 실패 사유|None)."""
            ms_all, s_cur = 0, s_from
            while s_cur - s_to > 0.01 and time.time() < t_end:
                obs = spot.observe(s_cur)
                d = assist.choose("entry", obs, worker_ok=False, now_mono=time.perf_counter())
                note("assist", zone="entry", decision=d.action, reason=d.reason, **d.params)
                if d.action == "use_spotter":
                    spot_steer(s_cur, why, obs=obs)
                elif d.action == "stop":
                    return ms_all, s_cur, d
                ms, r = go(min(s_cur - s_to, a.spot_chunk), "stand")
                ms_all += ms
                s_cur -= speed["stand"] * ms / 1000
                if r is None or (r.status != "completed" and not (r.status == "stopped" and r.reason == "budget"
                                                                   and ms > 300)):
                    note("warn", why=f"서서 걷기가 멈춤 ({None if r is None else r.status + '/' + str(r.reason)})")
                    break
            return ms_all, s_cur, None

        def stop_here(p, why):
            phase_go(p, why)
            note("fail", why=why)
            link.stop()

        if coop:
            ok, got = spotter_gate(o["s"])
            if not ok:
                stop_here("SPOTTER_UNAVAILABLE", f"관찰자 준비 안 됨 — 출발점에서 멈춤 ({got})")
                return 6
            phase_go("SPOTTER_READY", f"e {round(got.lateral_m * 100, 1)} cm")
        phase_go("LOCAL_ALIGNMENT", "coop" if coop else "solo")
        use_spot = coop or spot_ready()           # hint 모드: 관찰자가 되면 A 점 좌우 보기 대신 관찰자로
        if not use_spot:
            s_leg = aim_legs(o, "A 점") if o.get("legs") else look_sides("A 점 좌우 보기")
            if s_leg is not None and 0.15 < s_leg < a.pre_s + 0.25:
                o["s"] = s_leg
        s0 = o["s"]
        stand_m = max(0.0, s0 - a.crouch_at)
        note("enter", s_cm=s0 * 100, stand_cm=stand_m * 100, crawl_cm=(s0 - stand_m + a.trigger_in) * 100,
             v_stand=speed["stand"], v_crouch=speed["crouch"], spotter=a.spotter, use_spot=use_spot,
             policy=a.spotter_policy if a.spotter else "solo")
        if coop:
            # 서서 걷기 (관찰자 조향) → 낮추기 직전 진입 정렬 확인 (±lat_tol, 완화하지 않음). 안 맞으면 곧게 물러났다
            # 다시 (최대 entry_corrections 번), 그래도 안 되면 RECOVERY. 관찰자 값이 없으면 걷지 않고 멈춤.
            gate = EntryGate(lateral_tol=a.lat_tol, heading_tol_deg=a.yaw_tol, max_corrections=a.entry_corrections)
            stand_ms, s_cur = 0, s0
            while True:
                ms, s_cur, bad = steer_walk(s_cur, a.crouch_at, "서서 걷기")
                stand_ms += ms
                if bad is not None:
                    stop_here(bad.params.get("phase", "SAFETY_STOP"), f"진입 전 관찰값 없음 — 멈춤 ({bad.reason})")
                    return 8
                obs = spot.observe(s_cur)
                ok_obs = assist.choose("entry", obs, worker_ok=False, now_mono=time.perf_counter()).action == "use_spotter"
                g = gate.decide(obs.lateral_m if ok_obs else None, spot_state.get("h"))
                note("entry_gate", decision=g.action, reason=g.reason, **g.params)
                if g.action == "enter":
                    break
                if g.action == "correct":
                    back(a.gate_back / a.back_speed * 1000)
                    s_cur += a.gate_back
                    continue
                stop_here("ALIGNMENT_FAILED" if g.action == "recovery" else "OBSERVATION_STALE",
                          f"진입 정렬 실패 ({g.reason}) — 낮추지 않고 멈춤")
                return 7
        elif spot is None:
            stand_ms, r = go(stand_m, "stand")
            note("entry_gate", decision="not_applied", reason="solo: 낮추기 직전 좌우 관측 없음 (예전 방식)")
        else:
            # hint 모드 (예전 11-30 방식): 관찰자가 되면 고치고, 안 되면 그냥 걷는다
            stand_ms, left, s_cur = 0, stand_m, s0
            while left > 0.01:
                spot_steer(s_cur, "서서 걷기")
                ms, r = go(min(left, a.spot_chunk), "stand")
                stand_ms += ms
                moved = speed["stand"] * ms / 1000
                left -= moved
                s_cur -= moved
                if r is None or (r.status != "completed" and not (r.status == "stopped" and r.reason == "budget"
                                                                   and ms > 300)):
                    note("warn", why=f"서서 걷기가 멈춤 ({None if r is None else r.status + '/' + str(r.reason)})")
                    break
            note("entry_gate", decision="not_applied", reason="hint 모드")
        phase_go("HOPPER_ENTRY", "낮추고 기어 들어감")
        note("crouch", r=link.set_posture(a.crouch_mm, 800).get("reason"))
        remain = s0 - stand_m + a.trigger_in
        o = observe(); note("observe", **o)
        if o.get("s") is not None:               # 낮춘 뒤 아직 보이면 남은 거리를 다시 잼
            remain = o["s"] + a.trigger_in
        if not spot_steer(remain - a.trigger_in, "낮춘 뒤"):
            s_leg = aim_legs(o, "낮춘 뒤")
            if s_leg is not None and o.get("s") is None:
                remain = s_leg + a.trigger_in
            if s_leg is None:
                aim_wall(o, "낮춘 뒤")
        in_ms = 0
        while remain > 0.01:
            d = min(remain, a.crawl_chunk)
            ms, r = go(d, "crouch")
            in_ms += ms
            budget_ok = r is not None and r.status == "stopped" and r.reason == "budget" and ms > 300
            if budget_ok:   # 11-30 15회차: 초음파 budget 으로 끊겨도 실제로 걸었음 → 걸은 만큼 빼고 계속
                note("warn", why=f"budget 으로 끊김 ({ms} ms 걸음) — 계속 기어감")
            if r is None or (r.status not in ("completed",) and not budget_ok):
                note("warn", why=f"기어 들어가기가 멈춤 ({None if r is None else r.status + '/' + str(r.reason)})")
                break
            s_before = remain - a.trigger_in
            remain -= speed["crouch"] * ms / 1000
            o = observe(); note("observe", **o)
            if o.get("s") is not None:           # 보이면 쓰고 (속도도 다시 잼), 안 보이면 그냥 계산대로
                moved = s_before - o["s"]
                if 0.005 < moved < 0.3 and ms > 200:
                    speed["crouch"] = round(0.5 * speed["crouch"] + 0.5 * moved / (ms / 1000), 4)
                    note("speed", mode="crouch", m_s=speed["crouch"])
                remain = o["s"] + a.trigger_in
            if remain <= 0.01:
                break
            # 구역별 관측 정책: 관찰자(새 값) → 작업 로봇 자기 마커 → 마지막 blind_from 안에서 1 번만 그냥 → 멈춤
            sobs = spot.observe(remain - a.trigger_in) if (spot is not None and spot.axis) else None
            worker_ok = bool(o.get("legs")) or "T" in o
            dz = assist.choose("inside", sobs, worker_ok=worker_ok, now_mono=time.perf_counter(), remain_m=remain)
            note("assist", zone="inside", decision=dz.action, reason=dz.reason, **dz.params)
            if dz.action == "use_spotter" and spot_steer(remain - a.trigger_in, "기는 중", obs=sobs):
                continue
            if dz.action in ("use_spotter", "use_worker"):
                s_leg = aim_legs(o, "기는 중")
                if s_leg is not None and o.get("s") is None:
                    remain = s_leg + a.trigger_in
                if s_leg is None:
                    aim_wall(o, "기는 중")
                continue
            if dz.action == "blind_step":
                # 11-30 17회차: 마커가 하나도 안 보이는 채로 기다가 오른쪽 다리에 박힘 → 쏠림만큼 미리 왼쪽 (1 번만)
                note("aim", why="기는 중", by="blind_bias", turn=-a.blind_bias)
                turn_any(-a.blind_bias)
                continue
            # 멈춤: 보이는 것도 관찰값도 없음 → 기어 들어온 만큼 낮은 자세로 빠져나와 일어선 뒤 끝냄
            phase_go(dz.params.get("phase", "SAFETY_STOP"), dz.reason)
            note("fail", why=f"호퍼 안에서 관측 없음 — 빠져나옴 ({dz.reason})")
            back(in_ms / 0.8 + 300)
            note("stand", r=link.set_posture(0, 600).get("reason"))
            return 8
        note("arrived", crawl_ms=in_ms, remain_cm=round(remain * 100, 1))

        # ---- 3) 일어서 작동 → 빠져나오기
        phase_go("HOPPER_ACTUATION", "일어섬")
        note("lift", r=link.set_posture(0, 600).get("reason"))
        time.sleep(a.hold_s)
        o = observe(1); note("observe_lifted", **o)
        if spot is not None and getattr(spot, "stream", None) is not None:
            spot._frames(1)                       # 관찰자 사진 1 장 저장 (호퍼가 실제로 작동했는지 사람이 확인)
        phase_go("HOPPER_RETREAT", "낮추고 후진")
        note("crouch", r=link.set_posture(a.crouch_mm, 600).get("reason"))
        back(in_ms / 0.8 + 300)
        note("stand", r=link.set_posture(0, 600).get("reason"))
        phase_go("TASK_COMPLETED", "명령 끝")
        # 명령 완료 != 실제 작동: 작동 센서가 없어 actuation 은 unverified (사진으로 사람이 확인)
        note("done", what="호퍼 사이클 끝", crawl_ms=in_ms, stand_ms=stand_ms, actuation="unverified",
             phases=[p for p, _ in phase.history])
        return 0
    finally:
        try:
            link.stop()
        except Exception:
            pass
        for closer in (lambda: spot.stop_stream() if spot is not None else None,
                       lambda: slink.close() if slink is not None else None):
            try:
                closer()
            except Exception:  # noqa: BLE001
                pass
        (out / "run.json").write_text(json.dumps(log, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        if own_link:
            link.close()
        print("saved", out)


if __name__ == "__main__":
    raise SystemExit(main())
