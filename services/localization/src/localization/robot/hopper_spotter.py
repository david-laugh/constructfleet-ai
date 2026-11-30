"""관찰자(스포터) 로봇: 작업 로봇 뒤에 멈춰 서서 자기 카메라로 '작업 로봇이 호퍼 축에서 좌우로 얼마나 벗어났나'를 잰다.

2026-11-30 B′: 로봇 등에 마커를 붙이지 않는다. 관찰자는 움직이지 않으므로 호퍼 축은 관찰자 카메라 좌표에서 고정된 직선이다.
    1) calibrate(): 작업 로봇이 출발하기 전, 벽 마커 0 (위치) 과 다리 마커 8·9 (보이면) 로 축 직선을 한 번 잡는다.
       다리가 안 보이면 축 방향 = 마커 0 방향값을 여러 장 평균 (멈춘 카메라라 한 장의 ±10° 흔들림이 줄어듦).
    2) measure(s_worker): 작업 로봇(주황 몸통)을 색으로 찾아 화면 방향 θ 를 잰다. 축을 따라 관찰자 ~ 작업 로봇 거리는
       작업 로봇이 아는 입구까지 거리 s 로 정한다 (d = 관찰자~입구 − s). 그 방향선과 거리로 작업 로봇 위치를 놓고
       축에서의 좌우 어긋남 e (+ 오른쪽, 작업 로봇이 바라보는 방향 기준) 를 돌려준다.
    관찰자가 축에서 옆으로 δ 비켜 서 있어도 같은 화면 안의 비교라 e 오차는 δ·(1 − d/D) 정도로 입구에 가까울수록 작아짐.

좌표 (관찰자 카메라, 위에서 봄): x 오른쪽, z 앞. 축 n = 벽 쪽, r = 축의 오른쪽.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import requests

from localization.apriltag.detector import TagDetector
from localization.camera.mjpeg import _BOUNDARY_RE, MjpegParser

FLEET = Path(__file__).resolve().parents[3] / "config" / "fleet" / "robots.json"
REPO = Path(__file__).resolve().parents[3]
LEGS = (8, 9)
# 주황 몸통 (MechDog 프레임). OpenCV HSV: H 0..179
ORANGE_LO = np.array([5, 110, 90], np.uint8)
ORANGE_HI = np.array([24, 255, 255], np.uint8)


def fleet_robot(robot_id: str) -> dict:
    for r in json.loads(FLEET.read_text(encoding="utf-8"))["robots"]:
        if r["robot_id"] == robot_id:
            return r
    raise KeyError(robot_id)


def robot_camera(robot_id: str) -> tuple[str, str | None]:
    """(MJPEG URL, 기대하는 MAC 끝 6자리 대문자) — 핫스팟 STA 주소가 있으면 그것, 없으면 camera.url."""
    cam = fleet_robot(robot_id).get("camera") or {}
    sta = cam.get("sta") or {}
    url = sta.get("url") or cam.get("url")
    mac = sta.get("mac")
    return url, (mac.replace(":", "")[-6:].upper() if mac else None)


def ip_for_mac(mac: str) -> str | None:
    """PC ARP 표에서 MAC 의 IP (핫스팟 192.168.137.x). mDNS 이름 조회가 가끔 실패해서 (11-30) 대신 씀."""
    import re
    import subprocess
    want = mac.lower().replace(":", "-")
    out = subprocess.run(["arp", "-a"], capture_output=True, text=True, errors="replace").stdout
    for line in out.splitlines():
        m = re.match(r"\s*(\d+\.\d+\.\d+\.\d+)\s+([0-9a-fA-F-]{17})", line)
        if m and m.group(2).lower() == want:
            return m.group(1)
    return None


def _relay_camera(robot_id: str, relay: str) -> tuple[str | None, str | None, str | None]:
    """Camera through the local relay (localization.camera.relay): the ESP32 serves one client at a time, so every
    PC consumer (SLAM, hopper, spotter) reads the relay instead of the camera."""
    _, mac6 = robot_camera(robot_id)
    base = relay.rstrip("/")
    try:
        d = requests.get(f"{base}/{robot_id}/mdns", timeout=3).json()
        inst = d[0].get("instance") if d else None
    except Exception:  # noqa: BLE001
        return None, None, mac6
    if inst and mac6 and inst.upper().endswith(mac6):
        return f"{base}/{robot_id}/stream", inst, mac6
    return None, inst, mac6


def resolve_camera(robot_id: str, use_relay: bool = True) -> tuple[str | None, str | None, str | None]:
    """(사용할 스트림 URL, /mdns instance, 기대 MAC 끝 6자리). ARP 의 IP 먼저 (11-30: Windows mDNS 이름 풀이가
    요청마다 3~4 s 걸려 관찰자 프레임이 끊김) → 안 되면 mDNS 이름. 어느 쪽이든 /mdns 의 MAC 끝자리로 확인.
    DG_CAMERA_RELAY 가 있으면 PC 의 카메라 중계 주소 (camera.relay)."""
    import os
    relay = os.environ.get("DG_CAMERA_RELAY") if use_relay else None
    if relay:
        return _relay_camera(robot_id, relay)
    url, mac6 = robot_camera(robot_id)
    if not url:
        return None, None, mac6
    inst = None
    mac = ((fleet_robot(robot_id).get("camera") or {}).get("sta") or {}).get("mac")
    ip = ip_for_mac(mac) if mac else None
    if ip:
        host = url.split("//", 1)[1].split("/", 1)[0].split(":")[0]
        url2 = url.replace(host, ip, 1)
        inst = camera_identity(url2)
        if inst and mac6 and inst.upper().endswith(mac6):
            return url2, inst, mac6
    inst = camera_identity(url) or inst
    if inst and mac6 and inst.upper().endswith(mac6):
        return url, inst, mac6
    return None, inst, mac6


def camera_identity(stream_url: str, timeout_s: float = 4.0) -> str | None:
    """카메라 /mdns 의 instance 이름 (예: ESP-S3-EYE-UNKNOWN-F605A8). 핫스팟에서는 IP 가 바뀌므로 MAC 끝자리로 확인."""
    host = stream_url.split("//", 1)[1].split("/", 1)[0].split(":")[0]
    try:
        d = requests.get(f"http://{host}/mdns", timeout=timeout_s).json()
        return d[0].get("instance") if d else None
    except Exception:  # noqa: BLE001
        return None


def grab_frames(url: str, n: int, skip: int = 4, every: int = 2, timeout_s: float = 8.0) -> list[bytes]:
    out: list[bytes] = []
    with requests.get(url, stream=True, timeout=(3, 5)) as r:
        r.raise_for_status()
        m = _BOUNDARY_RE.search(r.headers.get("Content-Type", ""))
        parser = MjpegParser(m.group(1) if m else "123456789000000000000987654321")
        t_end, k = time.time() + timeout_s, 0
        for chunk in r.iter_content(8192):
            for _h, body in parser.feed(chunk):
                if body[:2] == b"\xff\xd8":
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


def tag_pose(corners, size_m, K, dist):
    h = size_m / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, np.asarray(corners, np.float32), K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    nz = cv2.Rodrigues(rvec)[0][:, 2]
    t = tvec.reshape(3)
    return float(t[0]), float(t[2]), math.degrees(math.atan2(-nz[0], -nz[2]))


def find_body(img: np.ndarray, min_px: int = 250) -> dict | None:
    """가장 큰 주황 덩어리 → 가운데 열 u (몸통 좌우 가운데: 덩어리 왼끝·오른끝의 중간), 폭, 아래끝 v."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, ORANGE_LO, ORANGE_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[i, cv2.CC_STAT_AREA])
    if area < min_px:
        return None
    x, y, w, h = (int(stats[i, k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
    cols = np.where((lab == i).any(axis=0))[0]
    # 폭의 가운데 (좌우 끝 각각 2 % 분위수: 튀는 점 몇 개는 버림)
    lo, hi = np.percentile(cols, 2), np.percentile(cols, 98)
    return {"u": float((lo + hi) / 2), "width_px": float(hi - lo), "area": area, "box": [x, y, w, h],
            "touch_edge": bool(x <= 1 or x + w >= img.shape[1] - 1)}


@dataclass
class Spotter:
    robot_id: str
    worker_id: str
    wall_id: int = 0
    wall_m: float = 0.084
    leg_m: float = 0.030
    out_dir: Path | None = None
    url: str = ""
    K: np.ndarray | None = None
    dist: np.ndarray | None = None
    axis: dict = field(default_factory=dict)      # W0, n, r (관찰자 카메라 좌표), D_wall, src
    frame_id: str = "hopper-01"
    body_w_m: float | None = None                 # worker orange body width seen from behind [m] (T8 static test)
    log: list = field(default_factory=list)

    def __post_init__(self):
        self.url, self.mac6 = robot_camera(self.robot_id)
        cal = (fleet_robot(self.robot_id).get("calibration") or {}).get("camera_intrinsics") or {}
        d = json.loads((REPO / cal["file"]).read_text(encoding="utf-8"))
        self.K = np.array(d["camera_matrix"], float)
        self.dist = np.array(d.get("distortion_coefficients") or [0, 0, 0, 0, 0], float).reshape(-1)
        self.det = TagDetector()
        self.det_small = TagDetector(refine="subpix")
        self.n_img = 0

    # ------------------------------------------------------------------ helpers
    def check_identity(self) -> tuple[bool, str | None]:
        url, inst, _ = resolve_camera(self.robot_id)
        if url:
            self.url = url
        return url is not None, inst

    def start_stream(self) -> None:
        """11-30: keep one MJPEG connection open (localization.camera.latest) instead of a new stream per request.
        Measured 40 s: mechdog-02 per-request 2.5 s/frame (P95 5.0 s) -> persistent 0.86 fps (interval P95 1.7 s)."""
        from localization.camera.latest import LatestFrames
        if getattr(self, "stream", None) is None and self.url:
            self.stream = LatestFrames(self.robot_id, self.url).start()

    def stop_stream(self) -> None:
        if getattr(self, "stream", None) is not None:
            self.stream.stop()
            self.stream = None

    def _frames(self, n: int, timeout_s: float = 6.0) -> list[np.ndarray]:
        """n frames received AFTER this call (never frames buffered before the worker stopped)."""
        st = getattr(self, "stream", None)
        if st is not None:
            from localization.common import mono_ns
            if st.url != self.url:
                st.set_url(self.url)
            fs = st.frames_after(mono_ns(), n, timeout_s)
            if not fs:
                raise TimeoutError(f"no new frame in {timeout_s:.0f} s ({st.stats().get('last_error')})")
            self.last_frame_mono = fs[-1].recv_mono_ns / 1e9
            jpgs = [f.jpeg for f in fs]
        else:
            jpgs = grab_frames(self.url, n, skip=2, every=1)
            self.last_frame_mono = time.perf_counter()
        imgs = []
        for jpg in jpgs:
            self.n_img += 1
            if self.out_dir is not None:
                (self.out_dir / f"spot_{self.n_img:03d}.jpg").write_bytes(jpg)
            imgs.append(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR))
        return imgs

    def _tags(self, img) -> dict[int, tuple]:
        fd, fs = self.det.detect(img), self.det_small.detect(img)
        big = {d.marker_id: d for d in fd.detections + fd.unregistered}
        small = {d.marker_id: d for d in fs.detections + fs.unregistered}
        out = {}
        d = big.get(self.wall_id) or small.get(self.wall_id)
        if d is not None:
            p = tag_pose(d.corners, self.wall_m, self.K, self.dist)
            if p:
                out[self.wall_id] = p
        for k in LEGS:
            d = small.get(k) or big.get(k)
            if d is not None:
                p = tag_pose(d.corners, self.leg_m, self.K, self.dist)
                if p:
                    out[k] = p
        return out

    # ------------------------------------------------------------------ 1) 축 잡기 (관찰자는 움직이지 않음)
    def calibrate(self, wall_offset: float, w2e: float, gap: float | None, frames: int = 12) -> dict:
        # 관찰자는 멈춰 있으므로 여러 번 부른 calibrate 의 관측을 모아 쓴다 (1 m 넘으면 다리 마커가 가끔만 잡힘)
        if not hasattr(self, "_acc"):
            self._acc = ([], {k: [] for k in LEGS})
        wall, legs = self._acc
        try:
            imgs = self._frames(frames)
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "why": f"관찰자 카메라: {str(e)[:60]}"}
        for img in imgs:
            t = self._tags(img)
            if self.wall_id in t:
                wall.append(t[self.wall_id])
            for k in LEGS:
                if k in t:
                    legs[k].append(t[k][:2])
        res = {"frames": frames, "seen_total": {self.wall_id: len(wall), **{k: len(v) for k, v in legs.items()}}}
        if len(wall) < max(2, frames // 3) and all(len(legs[k]) >= 2 for k in LEGS):
            # 11-30: 관찰자가 작업 로봇 뒤에 있으면 가운데 벽 마커 0 은 몸에 가려짐 → 두 다리(입구 양쪽)만으로 축:
            # 입구 가운데 M = 두 다리 가운데, 축 방향 = 다리 잇는 선에 수직 (관찰자에서 먼 쪽)
            L0, L1 = (np.median(np.array(legs[k]), axis=0) for k in LEGS)
            r = (L1 - L0) / max(1e-6, float(np.linalg.norm(L1 - L0)))
            n = np.array([-r[1], r[0]])
            if n[1] < 0:
                n = -n
            r = np.array([n[1], -n[0]])                 # 위 벽 경로와 같은 규칙 (+ 오른쪽)
            M = (L0 + L1) / 2
            W0 = M + w2e * n
            D_wall = float(W0 @ n)
            self.axis = {"W0": W0, "n": n, "r": r, "D_wall": D_wall, "D_entr": D_wall - w2e, "src": "legs_only"}
            res.update(ok=True, axis_src="legs_only", leg_gap_cm=round(float(np.linalg.norm(L1 - L0)) * 100, 1),
                       psi_axis_deg=round(math.degrees(math.atan2(n[0], n[1])), 1),
                       D_wall_cm=round(D_wall * 100, 1), D_entr_cm=round((D_wall - w2e) * 100, 1),
                       spotter_e_cm=round(float((np.zeros(2) - W0) @ r) * 100, 1))
            return res
        if len(wall) < max(2, frames // 3):
            res["ok"] = False
            res["why"] = "관찰자 화면에 벽 마커 0 이 안 보임"
            self.axis = {}
            return res
        x, z, _ = np.median(np.array(wall), axis=0)
        psi_tag = float(np.mean(np.array(wall)[:, 2]))          # 여러 장 평균 (멈춘 카메라)
        T = np.array([x, z])
        n = np.array([math.sin(math.radians(psi_tag)), math.cos(math.radians(psi_tag))])
        r = np.array([n[1], -n[0]])
        W0 = T - wall_offset * r
        src = "tag_yaw_mean"
        L = {k: np.median(np.array(v), axis=0) for k, v in legs.items() if len(v) >= 2}
        M = None
        if len(L) == 2:
            M = (L[LEGS[0]] + L[LEGS[1]]) / 2
        elif len(L) == 1 and gap is not None:
            k = next(iter(L))
            M = L[k] + (1 if k == LEGS[0] else -1) * gap / 2 * r
        if M is not None and np.linalg.norm(W0 - M) > 0.2:
            n = (W0 - M) / np.linalg.norm(W0 - M)
            r = np.array([n[1], -n[0]])
            W0 = T - wall_offset * r
            src = "legs+wall" if len(L) == 2 else f"leg{next(iter(L))}+wall"
        D_wall = float(W0 @ n)                     # 관찰자 카메라 ~ 벽(축 방향)
        self.axis = {"W0": W0, "n": n, "r": r, "D_wall": D_wall, "D_entr": D_wall - w2e, "src": src}
        res.update(ok=True, axis_src=src, psi_axis_deg=round(math.degrees(math.atan2(n[0], n[1])), 1),
                   D_wall_cm=round(D_wall * 100, 1), D_entr_cm=round((D_wall - w2e) * 100, 1),
                   spotter_e_cm=round(float((np.zeros(2) - W0) @ r) * 100, 1))
        return res

    # ------------------------------------------------------------------ 2) 작업 로봇 좌우 어긋남
    def measure(self, s_worker: float | None, frames: int = 3) -> dict:
        """s_worker: 작업 로봇 몸 중심 ~ 입구 거리 [m] (작업 로봇 추정). 반환 e (+ 오른쪽) [m] 또는 ok False."""
        if not self.axis:
            return {"ok": False, "why": "축을 아직 못 잡음"}
        us, widths, edge = [], [], 0
        try:
            imgs = self._frames(frames)
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "why": f"관찰자 카메라: {str(e)[:60]}"}
        for img in imgs:
            b = find_body(img)
            if b is None:
                continue
            us.append(b["u"])
            widths.append(b["width_px"])
            edge += int(b["touch_edge"])
        if not us:
            return {"ok": False, "why": "관찰자 화면에 작업 로봇(주황)이 안 보임"}
        u = float(np.median(us))
        fx, cx = float(self.K[0, 0]), float(self.K[0, 2])
        th = math.atan2(u - cx, fx)
        ray = np.array([math.sin(th), math.cos(th)])
        A = self.axis
        n, r, W0 = A["n"], A["r"], A["W0"]
        if s_worker is None:
            return {"ok": False, "why": "작업 로봇의 입구 거리 s 를 모름", "bearing_deg": round(math.degrees(th), 2)}
        d_axis = A["D_entr"] - s_worker                  # 관찰자 ~ 작업 로봇(몸 중심) 축 방향 거리
        if d_axis < 0.15 or ray @ n < 0.3:
            return {"ok": False, "why": f"거리 이상 (d {d_axis:.2f} m)", "bearing_deg": round(math.degrees(th), 2)}
        P = ray * (d_axis / float(ray @ n))
        e = float((P - W0) @ r)
        width = float(np.median(widths))
        # second, spotter-only depth: apparent body width (fx * W / px). body_w_m is calibrated in the static test (T8);
        # None -> no cross-check. Disagreement with the worker's own s lowers the confidence.
        d_width = float(self.K[0, 0]) * self.body_w_m / width if (self.body_w_m and width > 5) else None
        conf = len(us) / max(1, frames)
        if edge:
            conf *= 0.5
        if d_width is not None:
            dd = abs(d_width - float(ray @ P))
            conf *= 1.0 if dd < 0.10 else (0.6 if dd < 0.20 else 0.2)
        if self.axis.get("src") == "legs_only":
            conf *= 0.9
        return {"ok": True, "e": e, "e_cm": round(e * 100, 1), "bearing_deg": round(math.degrees(th), 2),
                "u_px": round(u, 1), "width_px": round(width, 1), "d_axis_cm": round(d_axis * 100, 1),
                "d_width_cm": None if d_width is None else round(d_width * 100, 1),
                "n_ok": len(us), "touch_edge": edge, "conf": round(conf, 2)}

    def observe(self, s_worker: float | None, frames: int = 2):
        """measure() as a RelativeObservation in the Hopper Local Frame (u = -(s_worker), v = e)."""
        from localization.robot.hopper_local import RelativeObservation
        m = self.measure(s_worker, frames=frames)
        t = getattr(self, "last_frame_mono", time.perf_counter())
        if not m.get("ok"):
            return RelativeObservation("hopper", self.frame_id, self.robot_id, self.worker_id, t, False,
                                       reason=str(m.get("why")), extra=m)
        return RelativeObservation("hopper", self.frame_id, self.robot_id, self.worker_id, t, True,
                                   lateral_m=m["e"], axial_m=None if s_worker is None else -s_worker,
                                   heading_deg=None, confidence=m["conf"], n_frames=m["n_ok"], extra=m)
