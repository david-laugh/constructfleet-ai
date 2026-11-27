"""낮은 포복 찾기 — 몸 높이 × 발 드는 높이(set_gait_params) × 보폭 조합으로 걸어 보고 전진 거리·흔들림을 잰다 (개인 시험, USB).

    python tools/crawl_sweep.py              # 기본 조합 전부
    python tools/crawl_sweep.py --quick      # 몇 개만

준비: 로봇을 바닥에 두고 **정면 60–70 cm 앞에 벽이나 큰 상자**(초음파로 거리를 잰다). 와이파이로 조종 (--usb 면 USB).
한 조합마다: 자세 → 걸음새 설정 → 앞 거리 → step 으로 SECONDS 동안 걷기 → 정지 → 앞 거리 → 기본 자세로 그만큼 뒤로.
흔들림 = 걷는 동안 IMU pitch 의 최대−최소 (위아래로 들썩이면 커진다, 참고값).
호퍼 높이 규칙(scenario.json "robot"): 기어갈 때 최고점 < 막대 끝 < 일어섰을 때 버켓 바닥 (11.5 cm).
  최고점 추정 = 섰을 때 최고점 14.8 cm + 몸 높이 + 들썩임(pitch 범위 × 몸 반 길이 10.7 cm). 자로 잰 값이 아니라 추정이다.
결과: data/crawl_sweep-<시각>.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario_robot import Repl, connect_wifi  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from dashboard.scenario import clearance, load_clearance  # noqa: E402

sys.stdout.reconfigure(errors="replace")
HERE = Path(__file__).resolve().parent.parent
SECONDS = 3.0
HALF_BODY_CM = 10.7                         # 몸 길이 214 mm 의 반 (앞·뒤 끝이 pitch 로 오르내리는 팔 길이)
SONAR_MIN, SONAR_MAX = 12.0, 76.0          # 초음파가 믿을 만한 범위 (cm, 팀 보정)

# (몸 높이 mm, 걸음새 (lift_ms, down_ms, 발 드는 높이 mm) 또는 None=기본, 보폭 step)
FULL = [
    (-15, None, 50), (-15, (100, 300, 15), 50),
    (-20, None, 50), (-20, (100, 300, 15), 50), (-20, (100, 300, 10), 50), (-20, (100, 300, 10), 80),
    (-25, (100, 300, 15), 50), (-25, (100, 300, 10), 50), (-25, (100, 300, 10), 80), (-25, (150, 400, 8), 80),
]
QUICK = [(-15, None, 50), (-20, (100, 300, 10), 50), (-25, (100, 300, 10), 80)]


def sonar(r: Repl) -> float | None:
    vals = []
    for _ in range(5):
        v = r.ev("i2csonar.getDistance()")
        if v and SONAR_MIN - 5 < v < 400:
            vals.append(v)      # 원시값 cm (팀 보정 기울기 0.94 → 차이는 약 6% 작게 나옴, 비교용으로 충분)
        time.sleep(0.05)
    return statistics.median(vals) if len(vals) >= 3 else None


def walk(r: Repl, step: int, seconds: float) -> list[float]:
    """걷는 동안 pitch 를 모은다. 로봇 감시 스레드(_sc_go/_sc_tick)를 써서 와이파이가 끊기면 1.5 s 안에 멈춘다."""
    pitches = []
    r.exec(f"_sc_go({step}, 0)")
    t_end = time.time() + seconds
    while time.time() < t_end:
        try:
            pitches.append(r.ev("(_sc_tick(), _dg_imu.read_angle()[1])[1]"))
        except Exception:
            pass
        time.sleep(0.15)
    r.exec("_sc_go(0, 0)")
    return pitches


def back(r: Repl, seconds: float) -> None:
    r.exec("_sc_go(-50, 0)")
    t_end = time.time() + seconds
    while time.time() < t_end:
        r.ev("_sc_tick()")
        time.sleep(0.3)
    r.exec("_sc_go(0, 0)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--com", default="COM5")
    ap.add_argument("--usb", action="store_true", help="USB 로 (기본은 와이파이)")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seconds", type=float, default=SECONDS)
    a = ap.parse_args()
    plan = QUICK if a.quick else FULL
    spec, _, stand = load_clearance(HERE / "scenario.json")
    for h in sorted({p[0] for p in plan}, reverse=True):
        r0 = clearance(spec, h, stand)
        print(f"몸 {h} mm → 일어서기 {stand:+} mm: 들썩임 허용 최대 {r0['bounce_allowed_cm']} cm")
    r = Repl(a.com) if a.usb else connect_wifi()
    out = HERE / "data" / f"crawl_sweep-{time.strftime('%m%d-%H%M%S')}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    try:
        if not r.ev("globals().get('mechdog') is not None and '_sc_tick' in globals()"):
            raise SystemExit("mechdog 없음 — 전원 순서 확인 (USB 분리 → 스위치 OFF → ON → USB)")
        print(f"배터리 {r.ev('__import__(\"Hiwonder\").Battery_power()') / 1000:.2f} V")
        d0 = sonar(r)
        print(f"앞 거리 {d0} cm")
        if d0 is None or d0 > 72:
            raise SystemExit("앞에 벽·상자가 안 잡힌다 — 정면 60–70 cm 앞에 놓아 주세요")
        for i, (h, gait, step) in enumerate(plan, 1):
            label = f"{i}/{len(plan)} 몸 {h} mm, 발 {'기본' if gait is None else f'{gait[2]} mm ({gait[0]}/{gait[1]} ms)'}, 보폭 {step}"
            if gait is not None:
                r.exec(f"mechdog.set_gait_params({gait[0]}, {gait[1]}, {gait[2]})")
            r.exec(f"mechdog.set_pose([0, 0, {h}], [0, 0, 0], 600)")
            time.sleep(1.0)
            before = sonar(r)
            if before is None or before < 25:
                print(f"{label}: 앞이 너무 가깝다 ({before}) — 중단")
                break
            p = walk(r, step, a.seconds)
            time.sleep(0.8)
            after = sonar(r)
            dist = None if after is None else round(before - after, 1)
            bounce = round(max(p) - min(p), 1) if len(p) > 3 else None
            v = None if dist is None else round(dist / a.seconds, 1)
            up = 0.0 if bounce is None else HALF_BODY_CM * math.sin(math.radians(bounce) / 2)
            spec.bounce_cm = up
            cl = clearance(spec, h, stand)
            print(f"{label}: 전진 {dist} cm ({v} cm/s), 흔들림 pitch {bounce}° → 최고점 약 {cl['crawl_top_cm']} cm "
                  f"{'OK' if cl['ok'] else '규칙 위반'} (들썩임 {up:.1f} / 허용 {cl['bounce_allowed_cm']} cm)")
            rows.append({"body_mm": h, "gait": "default" if gait is None else "/".join(map(str, gait)), "step": step,
                         "seconds": a.seconds, "before_cm": before, "after_cm": after, "forward_cm": dist,
                         "speed_cm_s": v, "pitch_range_deg": bounce,
                         "est_top_cm": cl["crawl_top_cm"], "rule_ok": cl["ok"]})
            # 원래 걸음새·자세로 돌아가서 그만큼 뒤로 (다음 조합이 같은 거리에서 시작하게)
            r.exec("mechdog.set_default_pose(duration=600)")
            if gait is not None:
                r.exec("mechdog.set_gait_params(100, 300, 20)")   # 예제 값 (기본값은 읽을 수 없음)
            time.sleep(0.8)
            if dist and dist > 1:
                back(r, min(dist / 6.8, 4.0))
                time.sleep(0.8)
    finally:
        try:
            r.exec("mechdog.move(0, 0)\nmechdog.set_default_pose(duration=600)")
        except Exception:
            pass
        r.close()
        if rows:
            with open(out, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f"저장: {out}")


if __name__ == "__main__":
    main()
