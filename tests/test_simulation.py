import importlib.util
import tempfile
import unittest
from pathlib import Path

import numpy as np

from server import Station


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "install requirements-sim.txt")
class ArmSimulationTests(unittest.IsolatedAsyncioTestCase):
    async def test_independent_servos_and_jaws(self):
        with tempfile.TemporaryDirectory() as folder:
            station = Station(folder=Path(folder), simulate=True)
            sim = station.backend
            start = sim.measured()
            goal = sim.measured()
            goal["left"][2] += .03
            await sim.grip("left", True)
            await sim.grip("right", False)
            for _ in range(60):
                await sim.send(goal)
                sim.step()
            np.testing.assert_allclose(sim.measured()["left"], goal["left"], atol=.001)
            np.testing.assert_allclose(sim.measured()["right"], start["right"], atol=.001)
            joints = sim.joints()
            for finger in ("left", "right"):
                self.assertLess(abs(joints[f"left_arm_gripper_{finger}_joint"]), .001)
                self.assertGreater(abs(joints[f"right_arm_gripper_{finger}_joint"]), .047)
            self.assertEqual(station.status()["backend"], "mujoco")
            station.start()
            station.stop()
            self.assertIn('"mujoco"', next(Path(folder).glob("*.jsonl")).read_text())
            self.assertFalse(station.live)
