import asyncio
import math
from pathlib import Path

from dashboard import scenario as scn
from dashboard.voice import match_quick, match_rules

HERE = Path(__file__).resolve().parent.parent


def fake_robot(runner_box, speed=50.0, reject=()):
    """mqtt_robot 흉내: 명령을 받으면 accepted, 어림 시간/speed 뒤 completed. stop 은 바로 completed."""
    sent = []

    def publish(topic, msg):
        if topic.endswith("/heartbeat"):
            return True
        sent.append(msg)
        loop = asyncio.get_running_loop()
        r = runner_box[0]
        if msg["action"] in reject:
            loop.call_soon(r.on_result, {"command_id": msg["command_id"], "status": "rejected",
                                         "error": {"code": "invalid_parameters", "message": "preset_name must be one of"}})
            return True
        p = msg["parameters"]
        t = 0.0
        if msg["action"] == "move":
            t = abs(p["distance_m"]) * 100 / 9.1
        elif msg["action"] == "turn":
            t = abs(math.degrees(p["angle_rad"])) / 10.5
        loop.call_later(t / speed, r.on_result, {"command_id": msg["command_id"], "status": "completed"})
        return True
    return sent, publish


def test_load_shipped_scenario():
    s, title, steps, quick = scn.load(HERE / "scenario.json")
    assert s.robot_id == "mechdog-01" and len(steps) == 16 and steps[-4]["preset"] == "stand_two_legs"
    assert set(quick) >= {"crouch", "standup", "forward", "back", "left", "right", "dump", "sit", "greet"}


def test_plan_splits_and_crawl_compensation():
    r = scn.Runner(scn.Settings(), lambda *_: True)
    cmds = r.plan({"do": "move", "distance_m": 0.70, "crouched": True}, None)
    assert len(cmds) == 2                                     # 0.70 / 0.73 = 0.96 m 요청 → 0.8 m 넘어 둘로
    assert abs(sum(c.amount for c in cmds) - 0.70) < 1e-9     # 실제로 갈 거리 합
    assert abs(cmds[0].params["distance_m"] - 0.35 / 0.73) < 1e-3
    turns = r.plan({"do": "turn", "deg": 180}, None)
    assert [round(math.degrees(c.params["angle_rad"])) for c in turns] == [90, 90]   # 로봇 한 번 최대 10 s
    assert len(r.plan({"do": "turn", "deg": -45}, None)) == 1


def test_full_run_pause_resume():
    async def go():
        box = [None]
        sent, pub = fake_robot(box, speed=40.0)
        notes = []
        r = scn.Runner(scn.Settings(), pub, on_note=lambda lv, tx: notes.append(tx))
        box[0] = r
        _, title, steps, _ = scn.load(HERE / "scenario.json")
        crawl = next(i for i, x in enumerate(steps) if x.get("crouched"))
        wait = next(i for i, x in enumerate(steps) if x["do"] == "wait")
        steps[wait] = {**steps[wait], "s": 0.2}                # 재료 받기 대기 짧게
        r.start(title, steps)
        await asyncio.sleep(0.05)
        while r.index < crawl:                                 # 기어가기 중에 멈춤
            await asyncio.sleep(0.005)
        await asyncio.sleep(0.03)
        assert r.pause("음성 정지")
        assert r.state == "paused" and r.index == crawl and 0 < r.remaining < steps[crawl]["distance_m"]
        assert sent[-1]["action"] == "stop"
        left = r.remaining
        assert r.resume()
        await asyncio.sleep(0.01)
        resumed = [m for m in sent if m["action"] == "move"][-1]
        assert abs(resumed["parameters"]["distance_m"] - round(left / 0.73, 3)) < 2e-3   # 남은 만큼만 다시
        for _ in range(400):
            if r.state != "running":
                break
            await asyncio.sleep(0.01)
        assert r.state == "done", notes
        acts = [m["action"] for m in sent]
        assert acts[0] == {"move": "move", "posture": "set_posture"}.get(steps[0]["do"]) and acts[-1] == "move"
        assert [m["parameters"]["preset_name"] for m in sent if m["action"] == "run_preset_action"] == ["stand_two_legs", "stand_four_legs"]
        seqs = [m["sequence"] for m in sent]
        assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
        assert all(m["schema_version"] == "robot-command.v1" and m["robot_id"] == "mechdog-01" for m in sent)
    asyncio.run(go())


def test_rejected_preset_fails_and_stops():
    async def go():
        box = [None]
        sent, pub = fake_robot(box, reject=("run_preset_action",))
        notes = []
        r = scn.Runner(scn.Settings(), pub, on_note=lambda lv, tx: notes.append(tx))
        box[0] = r
        r.start("붓기", [{"do": "action", "preset": "stand_two_legs", "name": "붓기"}])
        for _ in range(100):
            if r.state != "running":
                break
            await asyncio.sleep(0.01)
        assert r.state == "failed" and sent[-1]["action"] == "stop"
        assert any("rejected" in n for n in notes)
        assert not r.resume()                                  # 실패한 순서는 이어서 못 함
    asyncio.run(go())


def test_voice_words():
    assert match_rules("작업 시작") == "start" and match_rules("잠깐 멈춰") == "stop"
    assert match_rules("다시 시작해") == "resume"
    assert [match_quick(s) for s in ("엎드려", "일어서", "앞으로 가", "뒤로", "왼쪽으로 돌아", "오른쪽", "부어", "앉아", "인사해", "취소")] == \
        ["crouch", "standup", "forward", "back", "left", "right", "dump", "sit", "greet", "cancel"]


def test_link_lost_pauses_then_resumes():
    async def go():
        box = [None]
        sent, pub = fake_robot(box, speed=40.0)
        state = {"drop": True}
        def flaky(topic, msg):       # 첫 회전 명령에서 로봇 연결이 끊긴 것처럼 응답
            if msg.get("action") == "turn" and state["drop"]:
                state["drop"] = False
                sent.append(msg)
                asyncio.get_running_loop().call_later(0.05, box[0].on_result, {
                    "command_id": msg["command_id"], "status": "failed",
                    "error": {"code": "robot_unreachable", "message": "로봇 응답 없음"}})
                return True
            return pub(topic, msg)
        notes = []
        r = scn.Runner(scn.Settings(), flaky, on_note=lambda lv, tx: notes.append(tx))
        box[0] = r
        r.start("돌기", [{"do": "turn", "deg": 180, "name": "돌아서기"}, {"do": "wait", "s": 0.05, "name": "끝"}])
        for _ in range(100):
            if r.state != "running":
                break
            await asyncio.sleep(0.01)
        assert r.state == "paused" and r.index == 0 and r.remaining is not None and r.remaining > 90, (r.state, r.remaining, notes)
        assert any("연결 끊김" in n for n in notes)
        assert r.resume()
        for _ in range(400):
            if r.state != "running":
                break
            await asyncio.sleep(0.01)
        assert r.state == "done", notes
    asyncio.run(go())


def test_clearance_rule():
    """기어갈 때 최고점 < 막대 끝 < 일어섰을 때 버켓 바닥."""
    c = scn.Clearance(stand_top_cm=14.8, stand_bucket_cm=11.5, bounce_cm=0.0, margin_cm=0.5, push_cm=0.5)
    r = scn.clearance(c, -15)
    assert r["crawl_top_cm"] == 13.3 and not r["ok"] and r["raise_bucket_cm"] == 2.8
    c.stand_bucket_cm = 14.8                   # 버켓 바닥을 카메라 꼭대기 높이까지 올림
    assert scn.clearance(c, -15)["ok"] and scn.clearance(c, -15)["bounce_allowed_cm"] == 0.5
    c.stand_bucket_cm = 17.0                   # 더 올려도 버켓이 최고점이 될 뿐 여유는 그대로
    assert scn.clearance(c, -15)["bounce_allowed_cm"] == 0.5
    c.bounce_cm = 1.5
    assert not scn.clearance(c, -15)["ok"] and scn.clearance(c, -15, 15)["ok"]   # 일어설 때 +15 mm 면 통과
