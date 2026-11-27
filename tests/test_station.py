import asyncio
import json
import tempfile
import unittest
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer
from control import Control, SIDES
from backend import Bridge
from server import Station

POSE = [0., 0., 0., 0., 0., 0., 1.]
HANDS = {s: POSE[:] for s in SIDES}


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.control = Control(clock=lambda: self.now)
        self.control.observe(HANDS)
        self.control.engage(HANDS)

    def test_left_delta_independent_and_bounded(self):
        self.control.observe(dict(HANDS, left=[.1, 0, 0, 0, 0, 0, 1]))
        target = self.control.targets(.05)
        self.assertAlmostEqual(target["left"][0], .005)
        self.assertEqual(target["right"], POSE)

    def test_loss_requires_reengagement(self):
        self.control.observe(None)
        self.control.observe(HANDS)
        self.assertIsNone(self.control.targets(.05))

    def test_gap_and_workspace_hold_both(self):
        self.now += .5
        self.assertIsNone(self.control.targets(.05))
        self.control.observe(HANDS)
        self.control.engage(HANDS)
        self.control.observe(dict(HANDS, right=[.4,0,0,0,0,0,1]))
        self.assertIsNone(self.control.targets(.05))

    def test_invalid_quaternion(self):
        with self.assertRaises(ValueError):
            self.control.observe(dict(HANDS, right=[0]*7))


class StationTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.station = Station(folder=Path(self.folder.name))
        self.client = TestClient(TestServer(self.station.app()))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.folder.cleanup()

    async def test_pair_record_and_disconnect(self):
        phone = await self.client.ws_connect("/phone", headers={"Authorization":"Bearer "+self.station.key})
        console = await self.client.ws_connect("/console", origin=str(self.client.make_url("/")).rstrip("/"))
        async def action(cmd):
            await console.send_str(cmd)
            return await console.receive_json()
        await action("record")
        async def frame(hands):
            nonce = (await phone.receive_json())["sample"]
            await phone.send_json(dict(sample=nonce, hands=hands))
            await asyncio.sleep(.06)
        await frame(HANDS)
        self.assertEqual((await action("engage"))["state"], "Following")
        await frame(dict(HANDS, left=[.1,0,0,0,0,0,1]))
        await action("left-close")
        await frame(None)
        self.assertEqual((await action("status"))["state"], "Tracking lost")
        await action("finish")
        await phone.close()
        await console.close()
        records = [json.loads(line) for line in next(Path(self.folder.name).glob("*.jsonl")).read_text().splitlines()]
        kinds = {r["kind"] for r in records}
        self.assertTrue({"begin","phone","command","measured","gripper_command","end"} <= kinds)
        self.assertEqual(records[0]["data"]["backend"], "preview")

    async def test_unauthorized_phone(self):
        self.assertEqual((await self.client.get("/phone")).status, 401)

    async def test_origin_guard(self):
        self.assertEqual((await self.client.get("/console", headers={"Origin":"http://external.example"})).status, 403)

    async def test_disconnected_bridge_rejects_commands(self):
        with self.assertRaises(ValueError):
            await Bridge({},lambda *_:None).send(HANDS)


class BridgeProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_feedback_and_target_pair_on_loopback(self):
        from aiohttp import ClientSession, web
        from aiohttp.test_utils import TestServer
        inbox = asyncio.Queue()
        async def handler(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            async for packet in ws:
                msg = json.loads(packet.data)
                if msg["op"] == "subscribe":
                    await ws.send_json(dict(op="publish", topic=msg["topic"], msg={
                        "header":{"frame_id":"base"}, "pose":{"position":dict.fromkeys("xyz",0),
                        "orientation":dict(x=0,y=0,z=0,w=1)}}))
                elif msg["op"] == "publish":
                    await inbox.put(msg)
            return ws
        app = web.Application()
        app.router.add_get("/", handler)
        async with TestServer(app) as mock, ClientSession() as session:
            conf = {s: dict(frame="base", feedback="/"+s+"/feedback", command="/"+s+"/command",
                            gripper="/"+s+"/grip", open=0, closed=1) for s in SIDES}
            conf["url"] = str(mock.make_url("/")).replace("http:", "ws:")
            bridge = Bridge(conf, lambda *_:None)
            listener = asyncio.create_task(bridge.listen(session))
            try:
                async with asyncio.timeout(2):
                    while len(bridge.feedback) < 2:
                        await asyncio.sleep(.01)
                    self.assertEqual(bridge.measured(), HANDS)
                    await bridge.send(HANDS)
                    await bridge.grip("left", True)
                    messages = [await inbox.get() for _ in range(3)]
                    self.assertEqual([m["topic"] for m in messages], ["/left/command","/right/command","/left/grip"])
                    self.assertEqual(messages[0]["msg"]["header"]["frame_id"], "base")
                    self.assertEqual(messages[2]["msg"]["data"], [1])
            finally:
                listener.cancel()
                await asyncio.gather(listener, return_exceptions=True)
