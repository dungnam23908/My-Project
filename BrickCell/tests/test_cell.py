"""Headless regression exercises for motion, program flow, interlocks and CSV."""

import csv
import unittest
from tempfile import TemporaryDirectory

import numpy as np
from controller import DT, WAIT_TICKS, Cell, Motion
from kinematics import (
    HOME,
    LIMIT,
    PICK,
    PLACE,
    exp_rotation,
    fk,
    log_rotation,
    pose,
    transform,
)
from pendant import compile_tp
from telemetry import HEADER, Recorder, snapshot


def until(cell, pred, limit=4000):
    for _ in range(limit):
        if pred(cell):
            return
        cell.tick()
    raise AssertionError(
        f"Condition timed out in {cell.state}, line {cell.line}: {cell.message}"
    )


def finish(cell):
    until(cell, lambda c: cell.state not in ("Running", "Jogging"))


class Core(unittest.TestCase):
    def test_default_cycle_and_override(self):
        times = []
        for rate in (1.0, 1.0, 0.1):
            c = Cell()
            c.override = rate
            c.begin()
            until(c, lambda c: c.held is not None)
            grip = c.held.copy()
            for _ in range(12):
                c.tick()
                np.testing.assert_allclose(c.brick, fk(c.q) @ grip, atol=1e-7)
            finish(c)
            self.assertEqual(c.state, "Finished")
            self.assertTrue(c.placed)
            np.testing.assert_allclose(c.q, HOME)
            np.testing.assert_allclose(c.brick[:2, 3], PLACE[:2])
            self.assertEqual(c.outputs[1:], [False, False, True, False])
            self.assertEqual(c.reg[1:4], [1, 0, 1])
            times.append(c.cycle_ticks)
        self.assertEqual(times[0], times[1])
        self.assertGreater(times[2], times[1] * 4)

    def test_fault_branches(self):
        for key, expected in [(1, 10), (2, 20), (3, 40), (4, 40), ("timeout", 30)]:
            with self.subTest(key=key):
                c = Cell()
                if key == "timeout":
                    c.timeout_fault = True
                else:
                    c.inputs[key] = False
                c.begin()
                finish(c)
                self.assertEqual((c.state, c.reg[3]), ("Fault", expected))
                self.assertEqual(c.outputs[1:], [False, False, False, True])
                self.assertEqual(c.reg[1:3], [0, 1])

    def test_estop_freezes_pending_motion(self):
        for manual in (True, False):
            c = Cell()
            if manual:
                c.jog(c.targets["P"][2].q, "J")
            else:
                c.begin()
            until(c, lambda c: np.linalg.norm(c.q - HOME) > 0.05)
            c.interlock(True)
            q = c.q.copy()
            for _ in range(50):
                c.tick()
            np.testing.assert_array_equal(c.q, q)
            c.reset()
            with self.assertRaises(ValueError):
                c.begin()
            with self.assertRaises(ValueError):
                c.jog(HOME, "J")
            c.interlock(False)
            with self.assertRaises(ValueError):
                c.begin()
            c.reset()
            self.assertEqual(c.state, "Ready")
            c.begin()
            finish(c)
            self.assertTrue(c.placed)

    def test_loss_in_transit(self):
        for signal in ("pressure", "permissive"):
            c = Cell()
            c.begin()
            until(
                c,
                lambda c: (
                    c.held is not None
                    and np.linalg.norm(c.brick[:2, 3] - PICK[:2]) > 75
                ),
            )
            if signal == "pressure":
                c.drop_fault = True
            else:
                c.inputs[4] = False
            c.tick()
            q = c.q.copy()
            self.assertEqual(c.state, "Fault")
            self.assertEqual(c.reg[3], 20 if signal == "pressure" else 40)
            self.assertEqual(c.held is None, signal == "pressure")
            c.tick()
            np.testing.assert_array_equal(q, c.q)

    def test_wait_deadline_pause_and_step(self):
        c = Cell()
        c.source = "WAIT DI[3]=ON TIMEOUT LBL[9]\nR[1]=9\nLBL[9]\nEND"
        c.inputs[3] = False
        c.begin(single=True)
        for _ in range(WAIT_TICKS - 1):
            c.tick()
        self.assertEqual(c.pc, 0)
        c.pause()
        for _ in range(90):
            c.tick()
        self.assertEqual(c.wait_ticks, WAIT_TICKS - 1)
        c.begin(single=True)
        c.tick()
        self.assertEqual((c.state, c.pc), ("Paused", 2))
        c.begin()
        finish(c)
        self.assertEqual(c.reg[1], 0)

    def test_call_and_single_motion(self):
        c = Cell()
        c.source = "CALL TEST\nR[1]=R[2]+2\nEND\n/PROG TEST\nJ P[2]\nR[2]=21\nEND"
        c.begin(single=True)
        c.tick()
        self.assertEqual((c.state, c.sub, c.pc), ("Paused", "TEST", 0))
        c.begin(single=True)
        c.tick()
        self.assertIsNotNone(c.motion)
        c.pause()
        q = c.q.copy()
        for _ in range(10):
            c.tick()
        np.testing.assert_equal(q, c.q)
        c.begin(single=True)
        finish(c)
        self.assertEqual((c.state, c.sub, c.pc), ("Paused", "TEST", 1))
        np.testing.assert_allclose(c.q, c.targets["P"][1].q)
        c.begin()
        finish(c)
        self.assertEqual(c.reg[1], 23)

    def test_wrong_pick_and_wrong_release(self):
        c = Cell()
        c.output(1, True)
        self.assertIsNone(c.held)
        c.targets["P"][6].q = c.targets["P"][5].q.copy()  # release above station
        c.begin()
        finish(c)
        self.assertEqual((c.state, c.reg[3], c.placed), ("Fault", 50, False))

    def test_motion_geometry(self):
        c = Cell()
        end = c.targets["P"][6].q
        p0 = fk(c.q)[:3, 3]
        direction = fk(end)[:3, 3] - p0
        direction /= np.linalg.norm(direction)
        for kind in ("J", "L"):
            m = Motion(kind, c.q, end)
            q = c.q.copy()
            errors = []
            for _ in range(500):
                q, done = m.advance(q, 1.0)
                self.assertTrue(np.all(q >= LIMIT[:, 0]) and np.all(q <= LIMIT[:, 1]))
                errors.append(np.linalg.norm(np.cross(fk(q)[:3, 3] - p0, direction)))
                if done:
                    break
            self.assertTrue(done)
            if kind == "L":
                self.assertLess(max(errors), 0.16)
            else:
                self.assertGreater(max(errors), 20.0)

    def test_pose_conventions_and_pi(self):
        for p in (90.0, -90.0, 47.0):
            t = transform([100, 200, 300, 56, p, -72])
            np.testing.assert_allclose(transform(pose(t)), t, atol=1e-10)
        for angle in (0.0, np.pi - 1e-8, np.pi):
            a = exp_rotation(np.array([1.0, -2.0, 1.0]) * angle / np.sqrt(6))
            np.testing.assert_allclose(exp_rotation(log_rotation(a)), a, atol=1e-7)

    def test_invalid_source_rejected_without_moving(self):
        for text in (
            "L P[11]\nEND",
            "JMP LBL[404]\nEND",
            "CALL BAD\nEND",
            "LBL[1]\nLBL[1]\nEND",
            "DO[0]=ON\nEND",
            "R[1]=open(1)\nEND",
        ):
            with self.assertRaises(ValueError):
                compile_tp(text)
        c = Cell()
        c.source = "L P[10]\nEND"
        c.begin()
        c.tick()
        self.assertEqual(c.state, "Fault")
        np.testing.assert_array_equal(HOME, c.q)

    def test_csv_and_reset(self):
        c = Cell()
        with TemporaryDirectory() as path:
            log = Recorder(path)
            c.begin()
            while c.state == "Running":
                c.tick()
                log.offer(snapshot(c))
            log.close()
            self.assertFalse(log.error)
            with log.path.open() as f:
                data = list(csv.DictReader(f))
            self.assertEqual(list(data[-1]), HEADER)
            self.assertEqual(data[-1]["placed"], "1")
            self.assertEqual(len(data), c.cycle_ticks)
            self.assertEqual(data[-1]["state"], "Finished")
            self.assertAlmostEqual(float(data[-1]["cycle_active_s"]), len(data) * DT)
        q = c.q.copy()
        c.reset()
        np.testing.assert_array_equal(c.q, q)
        self.assertEqual(c.reg[1], 1)
        self.assertTrue(c.di(1))


if __name__ == "__main__":
    unittest.main()
