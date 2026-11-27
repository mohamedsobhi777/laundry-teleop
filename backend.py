"""Preview backend and explicit, configuration-driven ROS 2 rosbridge transport."""
import json
import time

from control import SIDES, pose


class Preview:
    def __init__(self):
        self.state = {s: [0., y, .4, 0., 0., 0., 1.] for s, y in zip(SIDES, (.2, -.2))}
        self.grips = dict.fromkeys(SIDES, 0.)

    def measured(self):
        return self.state.copy()

    async def send(self, targets):
        self.state.update(targets)

    async def grip(self, side, closed):
        self.grips[side] = float(closed)


class Bridge:
    def __init__(self, config, record):
        self.config = config
        self.record = record
        self.feedback = {}
        self.ws = None

    async def listen(self, session):
        async with session.ws_connect(self.config["url"], heartbeat=3, max_msg_size=16*1024**2) as ws:
            self.ws = ws
            subscriptions = dict(self.config.get("observations", {}))
            for side in SIDES:
                arm = self.config[side]
                subscriptions[arm["feedback"]] = "geometry_msgs/msg/PoseStamped"
                for field, typ in (("command", "geometry_msgs/msg/PoseStamped"), ("gripper", "std_msgs/msg/Float64MultiArray")):
                    await ws.send_json(dict(op="advertise", topic=arm[field], type=typ))
            for topic, typ in subscriptions.items():
                await ws.send_json(dict(op="subscribe", topic=topic, type=typ, queue_length=1))
            try:
                async for packet in ws:
                    msg = json.loads(packet.data)
                    if msg.get("op") != "publish":
                        continue
                    topic, data = msg["topic"], msg["msg"]
                    self.record("observation", dict(topic=topic, message=data))
                    for side in SIDES:
                        arm = self.config[side]
                        if topic == arm["feedback"] and data["header"]["frame_id"] == arm["frame"]:
                            p = data["pose"]
                            values = [p["position"][k] for k in "xyz"] + [p["orientation"][k] for k in "xyzw"]
                            self.feedback[side] = time.monotonic(), pose(values).tolist()
            finally:
                self.ws = None
                self.feedback.clear()

    def measured(self):
        if self.ws is None or any(time.monotonic()-self.feedback.get(s, (-1e9,))[0] > .35 for s in SIDES):
            raise ValueError("Waiting for fresh arm feedback in configured frames")
        return {s: self.feedback[s][1] for s in SIDES}

    async def send(self, targets):
        self.measured()
        for s, p in targets.items():
            arm = self.config[s]
            ns = time.time_ns()
            header = dict(frame_id=arm["frame"], stamp=dict(sec=ns//10**9, nanosec=ns%10**9))
            msg = dict(header=header, pose=dict(position=dict(zip("xyz", p[:3])), orientation=dict(zip("xyzw", p[3:]))))
            await self.ws.send_json(dict(op="publish", topic=arm["command"], msg=msg))

    async def grip(self, side, closed):
        self.measured()
        arm = self.config[side]
        await self.ws.send_json(dict(op="publish", topic=arm["gripper"], msg=dict(data=[arm["closed" if closed else "open"]])))
