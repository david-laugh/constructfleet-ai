"""ConstructFleet AI tabs: /api/infra aggregates real metric endpoints (fake services here) and /cam proxies the
camera MJPEG byte-for-byte. No MQTT, no robot."""
import asyncio
import json

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from dashboard import server as srv

FRAME = b"--dgrelayframe\r\nContent-Type: image/jpeg\r\nContent-Length: 6\r\n\r\n\xff\xd8abcd\r\n"


def fake_services():
    app = web.Application()

    async def status(_r):
        return web.json_response({"cameras": {"mechdog-01": {"state": "connected", "fps": 8.8, "newest_age_s": 0.1}},
                                  "bridge": {"connected": True, "rtt_ms": {"p50": 42.0}}, "counts": {"frames_in": 9}})

    async def world(_r):
        return web.json_response({"map": {"version": 7}, "cells": [1] * 1000,
                                  "robots": [{"id": "mechdog-01", "pose": [0.1, 0.2, 0.0], "panel": {"pose_basis": "slam"}}]})

    async def yolo(_r):
        return web.json_response({"detector": "yolo26n_6cls_box.pt@conf0.4", "inference_ms": {"p50": 7.0}, "robots": {}})

    async def stream(_r):
        resp = web.StreamResponse(headers={"Content-Type": "multipart/x-mixed-replace;boundary=dgrelayframe"})
        await resp.prepare(_r)
        await resp.write(FRAME)
        return resp
    app.router.add_get("/status", status)
    app.router.add_get("/world.json", world)
    app.router.add_get("/metrics", yolo)
    app.router.add_get("/mechdog-01/stream", stream)
    return app


def test_infra_api_and_camera_proxy(monkeypatch):
    async def run():
        up = TestServer(fake_services())
        await up.start_server()
        base = f"http://127.0.0.1:{up.port}"
        monkeypatch.setenv("CF_GATEWAY_URL", base)
        monkeypatch.setenv("CF_FLEET_URL", base)
        monkeypatch.setenv("CF_YOLO_METRICS", base + "/metrics")
        app = web.Application()
        app.router.add_get("/api/infra", srv.api_infra)
        app.router.add_get("/cam/{rid}/stream", srv.cam_proxy)
        cl = TestClient(TestServer(app))
        await cl.start_server()
        try:
            d = await (await cl.get("/api/infra")).json()
            assert d["gateway"]["ok"] and d["gateway"]["data"]["bridge"]["rtt_ms"]["p50"] == 42.0
            assert d["fleet"]["data"] == {"robots": [{"id": "mechdog-01", "pose": [0.1, 0.2, 0.0],
                                                      "panel": {"pose_basis": "slam"}}], "map": 7}
            assert d["yolo"][0]["data"]["detector"].startswith("yolo26n") and d["containers"]["collected"] is False
            r = await cl.get("/cam/mechdog-01/stream")
            assert r.headers["Content-Type"].startswith("multipart/x-mixed-replace")
            assert await r.read() == FRAME                       # byte-identical relay
            assert (await cl.get("/cam/bad..id/stream")).status == 400
        finally:
            await cl.close()
            await up.close()
    asyncio.run(run())


def test_pages_have_tabs():
    for p in ("index.html", "mission.html", "cameras.html", "infra.html"):
        assert '/static/nav.js' in (srv.STATIC / p).read_text(encoding="utf-8"), p
    nav = (srv.STATIC / "nav.js").read_text(encoding="utf-8")
    for t in ("Mission Control", "World Map", "Cameras & Perception", "Robots", "AI Infrastructure", "Runs & Logs"):
        assert t in nav
