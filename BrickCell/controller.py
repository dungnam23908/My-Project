"""Fixed-step offline control. No dependency on Qt, rendering, wall clock or CSV."""

import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from kinematics import (
    HOME,
    LIMIT,
    PICK,
    PLACE,
    defaults,
    exp_rotation,
    fk,
    log_rotation,
    solve,
    transform,
    translated,
)
from pendant import DEFAULT, compile_tp

DT = 0.04
WAIT_TICKS = 75
RATE = np.deg2rad([50, 40, 45, 85, 75, 110])
DI = (
    "Part_Present",
    "Gripper_Pressure_OK",
    "PLC_Start",
    "PLC_Permissive",
    "Grip_Confirmed",
    "Place_Confirmed",
)
DO = ("Gripper_Close", "Robot_Busy", "Cycle_Complete", "Fault_Lamp")
BRICK_H = 105.0
BRICK_START = translated(*PICK) @ translated(z=-BRICK_H / 2)
BRICK_END = translated(*PLACE) @ translated(z=-BRICK_H / 2)


@dataclass
class Target:
    name: str
    q: np.ndarray | None


class Motion:
    def __init__(self, kind, start, end):
        self.kind = kind
        self.start, self.end = start.copy(), end.copy()
        self.t0, self.t1 = fk(start), fk(end)
        self.rot = log_rotation(self.t1[:3, :3] @ self.t0[:3, :3].T)
        self.progress = 0.0
        if kind == "J":
            self.duration = max(DT, np.max(abs(end - start) / RATE))
        else:
            self.duration = max(
                DT,
                np.linalg.norm(self.t1[:3, 3] - self.t0[:3, 3]) / 520.0,
                np.linalg.norm(self.rot) / math.radians(72),
            )

    def advance(self, current, override):
        step = DT * override / self.duration
        for _ in range(9):
            u = min(1.0, self.progress + step)
            if self.kind == "J":
                q = self.start + u * (self.end - self.start)
            else:
                goal = self.t0.copy()
                goal[:3, 3] += u * (self.t1[:3, 3] - self.t0[:3, 3])
                goal[:3, :3] = exp_rotation(u * self.rot) @ self.t0[:3, :3]
                q = solve(goal, current, 24)
                ratio = np.max(abs(q - current) / (RATE * DT * override))
                if ratio > 1.02:
                    step *= 0.90 / ratio
                    continue
            self.progress = u
            return q, u >= 1.0
        raise ValueError("Linear move stalled near a joint limit or singularity.")


class Cell:
    def __init__(self):
        names, poses = defaults()
        self.targets = {
            "P": [Target(n, q) for n, q in zip(names, poses)]
            + [Target("Unused", None) for _ in range(2)],
            "PR": [Target("Retreat", poses[-1].copy())]
            + [Target("Unused", None) for _ in range(4)],
        }
        self.q = HOME.copy()
        self.reg = [0.0] * 11  # addresses use one-based indexing
        self.inputs = [False, True, True, True, True]
        self.estop = self.drop_fault = self.timeout_fault = False
        self.override = 1.0
        self.ticks = self.cycle = 0
        self.source = DEFAULT
        self.trail = deque(maxlen=3000)
        self.reset()

    def reset(self):
        """Preserve joints, taught data, numeric registers, toggles and E-stop latch."""
        self.motion = None
        self.programs = None
        self.stack = []
        self.sub, self.pc, self.line = "MAIN", 0, 0
        self.outputs = [False] * 5
        self.brick = BRICK_START.copy()
        self.held = None  # TCP-from-brick transform while attached
        self.placed = False
        self.wait_ticks = self.cycle_ticks = 0
        self.single = False
        self.state = "Interlocked" if self.estop else "Ready"
        self.outputs[4] = self.estop
        self.message = (
            "Interlock latched." if self.estop else "Ready at pickup station."
        )
        self.trail.clear()

    def di(self, n):
        if n == 1:
            return (
                self.inputs[1]
                and self.held is None
                and np.linalg.norm(self.brick[:3, 3] - BRICK_START[:3, 3]) < 3
            )
        if n == 2:
            return self.inputs[2] and not self.drop_fault
        if n == 5:
            return self.held is not None and self.di(2) and not self.timeout_fault
        if n == 6:
            return self.placed and not self.timeout_fault
        return self.inputs[n]

    def put_down(self, allow_place):
        if self.held is None:
            return
        self.held = None
        p = self.brick[:3, 3]
        # Simplified settling: support is either station top or floor.
        for top in (PICK, PLACE):
            if max(abs(p[:2] - top[:2])) < 205 and p[2] >= top[2] - BRICK_H / 2 - 15:
                support = top[2] - BRICK_H
                break
        else:
            support = 0.0
        self.placed = bool(
            allow_place
            and np.linalg.norm(p - BRICK_END[:3, 3]) < 18
            and np.linalg.norm(log_rotation(self.brick[:3, :3])) < 0.12
        )
        self.brick = (
            BRICK_END.copy()
            if self.placed
            else translated(*p[:2], support + BRICK_H / 2)
        )

    def output(self, n, value):
        self.outputs[n] = value
        if n != 1:
            return
        if not value:
            self.put_down(True)
        elif self.di(1) and self.di(2):
            t = fk(self.q)
            downward = transform([*PICK, 180, 0, 0])
            if (
                np.linalg.norm(t[:3, 3] - PICK) < 18
                and np.linalg.norm(log_rotation(t[:3, :3] @ downward[:3, :3].T)) < 0.12
            ):
                self.held = np.linalg.inv(t) @ self.brick

    def stop(self, msg):
        self.motion = None
        self.outputs[2:5] = [False, False, True]
        self.state = "Interlocked" if self.estop else "Fault"
        self.message = msg

    def interlock(self, latched):
        self.estop = latched
        if latched:
            self.stop("Emergency stop latched. Release interlock, then Reset.")
        else:
            self.state = "Fault"
            self.message = "Interlock released. Reset required."

    def feedback(self):
        if self.estop:
            return
        if self.held is not None and not self.di(2):
            self.put_down(False)
            self.outputs[1] = False
            self.reg[3] = 20
            self.stop("Grip pressure lost. Brick dropped; reset the exercise.")

        elif self.state in ("Running", "Paused") and self.outputs[2] and not self.di(4):
            self.reg[3] = 40
            self.stop("PLC permissive lost while busy. Reset required.")

    def begin(self, single=False):
        if self.estop or self.state not in ("Paused", "Ready"):
            raise ValueError("Reset the exercise or finish the active operation first.")
        if self.programs is None:
            self.programs = compile_tp(self.source)
            self.cycle += 1
            self.cycle_ticks = 0
        self.single = single
        self.state = "Running"
        self.message = "Executing one line." if single else "Program running."

    def jog(self, q, kind):
        if self.estop or self.state != "Ready":
            raise ValueError("Jogging requires Ready with the interlock released.")
        if (
            not np.all(np.isfinite(q))
            or np.any(q < LIMIT[:, 0])
            or np.any(q > LIMIT[:, 1])
        ):
            raise ValueError("Target exceeds the teaching joint limits.")
        self.motion = Motion(kind, self.q, q)
        self.state = "Jogging"
        self.message = f"{kind} move to jog target."

    def pause(self):
        if self.state == "Running":
            self.state, self.message = "Paused", "Program paused."
        elif self.state == "Jogging":
            self.motion = None
            self.state, self.message = "Ready", "Jog stopped."

    def tick(self):
        self.ticks += 1
        if self.estop:
            return
        self.feedback()
        if self.state not in ("Running", "Jogging"):
            return
        if self.state == "Running":
            self.cycle_ticks += 1
        try:
            if self.motion:
                self.q, finished = self.motion.advance(self.q, self.override)
                tcp = fk(self.q)
                self.trail.append(tcp[:3, 3].copy())
                if self.held is not None:
                    self.brick = tcp @ self.held
                if finished:
                    self.motion = None
                    if self.state == "Jogging":
                        self.state, self.message = "Ready", "Jog target reached."
                    else:
                        self.finish_line()
                return
            self.execute()
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            self.stop(str(exc))

    def finish_line(self):
        self.pc += 1
        self.wait_ticks = 0
        if self.single:
            self.state = "Paused"

    def execute(self):
        block = self.programs[self.sub]
        op = block.code[self.pc]
        self.line = op.line
        k, a = op.kind, op.args
        if k == "MOVE":
            kind, bank, index = a
            target = self.targets[bank][int(index) - 1]
            if target.q is None:
                raise ValueError(f"{bank}[{index}] has no taught pose.")
            self.motion = Motion(kind, self.q, target.q)
            return
        if k == "OUT":
            self.output(int(a[0]), a[1] == "ON")
        elif k in ("IF", "WAIT"):
            matches = self.di(int(a[0])) == (a[1] == "ON")
            if k == "WAIT" and not matches:
                self.wait_ticks += 1
                if self.wait_ticks < WAIT_TICKS:
                    return
            if (k == "IF" and matches) or (k == "WAIT" and not matches):
                self.pc = block.labels[int(a[2])] - 1
        elif k == "IFREG" and self.reg[int(a[0])] == float(a[1]):
            self.pc = block.labels[int(a[2])] - 1
        elif k == "JUMP":
            self.pc = block.labels[int(a[0])] - 1
        elif k == "CALL":
            if len(self.stack) >= 16:
                raise ValueError("Call depth exceeds 16.")
            self.stack.append((self.sub, self.pc))
            self.sub, self.pc = a[0], -1
        elif k == "END":
            if self.stack:
                self.sub, self.pc = self.stack.pop()
            else:
                self.state = "Fault" if self.outputs[4] else "Finished"
                self.message = (
                    f"Program fault. Diagnostic R[3] = {self.reg[3]:g}."
                    if self.outputs[4]
                    else "Program finished."
                )
                return
        elif k in ("SET", "COPY"):
            value = float(a[1]) if k == "SET" else self.reg[int(a[1])]
            if k == "COPY" and a[2]:
                value += float(a[3]) * (1 if a[2] == "+" else -1)
            if not math.isfinite(value):
                raise ValueError("Register value must be finite.")
            self.reg[int(a[0])] = value
        self.finish_line()
