import argparse
import asyncio
import ipaddress
import json
import secrets
import time
from pathlib import Path
from uuid import uuid4

import numpy as np
from aiohttp import ClientSession, WSMsgType, web

from backend import Bridge, Preview
from control import Control, SIDES


class Station:
    def __init__(self, config=None, folder=Path("episodes"), *, simulate=False, viewer=False):
        if config and simulate:
            raise ValueError("Select one backend")
        self.mode = "robot" if config else "mujoco" if simulate else "preview"
        self.folder = folder
        self.file = None
        self.episode = None
        self.phone = False
        self.operator = False
        self.lease = 0.
        self.live = config is not None
        axes = np.array(config["phone_to_robot_rotation"]) if config else np.eye(3)
        if axes.shape != (3,3) or not np.allclose(axes.T @ axes, np.eye(3)) or not np.isclose(np.linalg.det(axes), 1):
            raise ValueError("Camera alignment must be a proper rotation")
        if config:
            for side in SIDES:
                arm = config[side]
                if not arm["frame"] or arm["frame"].startswith("VERIFY") or not all(
                    isinstance(arm[k], (int, float)) and np.isfinite(arm[k]) for k in ("open", "closed")
                ):
                    raise ValueError(f"Configure verified {side} pose frame and gripper endpoints")
        if simulate:
            axes = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
        self.control = Control(axes)
        self.backend = Bridge(config, self.record) if config else Preview()
        if simulate:
            from simulation import ArmSimulation
            self.backend = ArmSimulation(viewer=viewer)
        self.key = secrets.token_urlsafe(18)

    def record(self, kind, data):
        if self.file:
            self.file.write(json.dumps(dict(received_ns=time.time_ns(), kind=kind, data=data), allow_nan=False)+"\n")

    def start(self):
        if self.file:
            return
        self.folder.mkdir(parents=True, exist_ok=True)
        self.episode = uuid4().hex
        self.file = (self.folder / (self.episode+".jsonl")).open("x", buffering=1)
        self.record("begin", {"backend":self.mode})

    def stop(self):
        if self.file:
            self.record("end", {})
            self.file.close()
            self.file = self.episode = None

    async def phone_socket(self, request):
        if not secrets.compare_digest(request.headers.get("Authorization", ""), "Bearer "+self.key):
            raise web.HTTPUnauthorized()
        if self.phone:
            raise web.HTTPConflict()
        self.phone = True
        ws = web.WebSocketResponse(max_msg_size=4096)
        try:
            await ws.prepare(request)
            while True:
                nonce = secrets.token_hex(5)
                await ws.send_json({"sample":nonce})
                msg = await ws.receive(timeout=.35)
                if msg.type != WSMsgType.TEXT:
                    break
                frame = json.loads(msg.data)
                if frame["sample"] != nonce:
                    break
                self.control.observe(frame["hands"])
                self.record("phone", frame)
                await asyncio.sleep(.04)
        except (TimeoutError, KeyError, TypeError, ValueError, ConnectionError):
            pass
        finally:
            self.phone = False
            self.control.observe(None)
            await ws.close()
        return ws

    def status(self):
        try:
            measured = self.backend.measured()
        except ValueError:
            measured = None
        return dict(backend=self.mode, phone=self.phone,
                    tracking=self.control.tracked is not None and time.monotonic()-self.control.seen < .35,
                    state=self.control.reason, poses=measured, episode=self.episode)

    async def console(self, request):
        if not ipaddress.ip_address(request.remote).is_loopback or request.headers.get("Origin") != f"{request.scheme}://{request.host}" or request.host.split(":")[0] not in ("127.0.0.1","localhost"):
            raise web.HTTPForbidden()
        if self.operator:
            raise web.HTTPConflict()
        self.operator = True
        ws = web.WebSocketResponse(max_msg_size=4096)
        try:
            await ws.prepare(request)
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    break
                action = msg.data
                try:
                    if action == "engage":
                        self.control.engage(self.backend.measured())
                        self.lease = time.monotonic()
                    elif action == "hold":
                        self.control.hold("Pedal released")
                    elif action == "keep":
                        self.lease = time.monotonic()
                    elif action == "record":
                        self.start()
                    elif action == "finish":
                        self.stop()
                    elif action in ("left-open","left-close","right-open","right-close") and self.control.anchor:
                        side, state = action.split("-")
                        await self.backend.grip(side, state == "close")
                        self.record("gripper_command", dict(side=side, state=state))
                except (ValueError, ConnectionError) as exc:
                    self.control.hold(str(exc))
                await ws.send_json(self.status())
        finally:
            self.control.hold("Operator disconnected")
            self.operator = False
            self.stop()
        return ws

    async def tick(self):
        while True:
            await asyncio.sleep(.05)
            if self.control.anchor and time.monotonic()-self.lease > .35:
                self.control.hold("Pedal timeout")
            target = self.control.targets(.05)
            if self.mode == "mujoco":
                self.backend.step()
                self.record("simulation_state", self.backend.joints())
            if target:
                try:
                    await asyncio.wait_for(self.backend.send(target), .15)
                    self.record("command", target)
                    self.record("measured", self.backend.measured())
                except (ValueError, TimeoutError, ConnectionError, RuntimeError) as exc:
                    self.control.hold(str(exc))

    async def lifecycle(self, app):
        async with ClientSession() as session:
            jobs = [asyncio.create_task(self.tick())]
            if self.live:
                jobs.append(asyncio.create_task(self.backend.listen(session)))
            try:
                yield
            finally:
                for job in jobs:
                    job.cancel()
                await asyncio.gather(*jobs, return_exceptions=True)
                self.stop()
                if self.mode == "mujoco":
                    self.backend.close()

    def app(self):
        app = web.Application()
        async def dashboard(request):
            return web.FileResponse(Path(__file__).with_name("console.html"))
        app.router.add_get("/", dashboard)
        app.router.add_get("/phone", self.phone_socket)
        app.router.add_get("/console", self.console)
        app.cleanup_ctx.append(self.lifecycle)
        return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--robot-config", type=Path)
    modes.add_argument("--mujoco", action="store_true", help="Use the local dual-arm physics model")
    parser.add_argument("--viewer", action="store_true", help="Show the native MuJoCo viewer")
    args = parser.parse_args()
    if args.viewer and not args.mujoco:
        parser.error("--viewer requires --mujoco")
    station = Station(json.loads(args.robot_config.read_text()) if args.robot_config else None,
                      simulate=args.mujoco, viewer=args.viewer)
    print("iPhone pairing token:", station.key, flush=True)
    web.run_app(station.app(), host=args.bind, port=args.port)
