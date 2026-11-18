"""넘어짐 감지: 로봇 telemetry 의 roll_deg / pitch_deg 로 판단한다 (로봇 펌웨어는 손대지 않음).

- 둘 중 하나라도 FALL_DEG(기본 45°) 이상으로 연속 2번(텔레메트리 약 0.4 s 간격 → 약 1초 안) 기울면 넘어짐.
- 다시 RECOVER_DEG(기본 30°) 아래로 연속 2번 들어오면 일어섬. 두 값 사이(30~45°)는 상태 유지 → 경계에서 깜빡이지 않음.
- 각도가 없으면(IMU 없음·오류) 판단하지 않고 그대로 둔다.
"""
from __future__ import annotations

from dataclasses import dataclass

FALL_DEG = 45.0
RECOVER_DEG = 30.0
CONFIRM_N = 2


def tilt_of(tel: dict) -> float | None:
    """roll·pitch 중 더 큰 기울기 (절댓값, 도). 둘 다 없으면 None."""
    vals = [abs(float(tel[k])) for k in ("roll_deg", "pitch_deg") if isinstance(tel.get(k), (int, float))]
    return max(vals) if vals else None


@dataclass
class FallWatch:
    fall_deg: float = FALL_DEG
    recover_deg: float = RECOVER_DEG
    fallen: bool = False
    tilt: float | None = None
    _n: int = 0

    def update(self, tel: dict) -> str | None:
        """텔레메트리 한 개를 넣는다. 상태가 바뀌면 "fell" 또는 "recovered", 아니면 None."""
        t = tilt_of(tel)
        if t is None:
            return None
        self.tilt = t
        beyond = t < self.recover_deg if self.fallen else t >= self.fall_deg
        self._n = self._n + 1 if beyond else 0
        if self._n < CONFIRM_N:
            return None
        self._n = 0
        self.fallen = not self.fallen
        return "fell" if self.fallen else "recovered"
