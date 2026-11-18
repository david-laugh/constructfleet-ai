from dashboard.fall import FallWatch, tilt_of


def test_tilt_of():
    assert tilt_of({"roll_deg": -60.5, "pitch_deg": 3}) == 60.5
    assert tilt_of({"roll_deg": None, "pitch_deg": None}) is None
    assert tilt_of({}) is None


def test_fall_and_recover_need_two_samples():
    w = FallWatch()
    assert w.update({"roll_deg": 2, "pitch_deg": 1}) is None
    assert w.update({"roll_deg": 80, "pitch_deg": 0}) is None      # 한 번 튄 값은 무시
    assert w.update({"roll_deg": 3, "pitch_deg": 0}) is None and not w.fallen
    assert w.update({"roll_deg": 85, "pitch_deg": 0}) is None
    assert w.update({"roll_deg": 0, "pitch_deg": -70}) == "fell" and w.fallen
    assert w.update({"roll_deg": 40, "pitch_deg": 0}) is None and w.fallen   # 30~45° 는 그대로
    assert w.update({"roll_deg": 40, "pitch_deg": 0}) is None and w.fallen
    assert w.update({"roll_deg": 5, "pitch_deg": 0}) is None
    assert w.update({"roll_deg": None, "pitch_deg": None}) is None            # 값 없음 → 판단 안 함
    assert w.update({"roll_deg": 4, "pitch_deg": 0}) == "recovered" and not w.fallen
