"""CSV worker receives immutable scalar snapshots only, never a controller reference."""

import csv
from datetime import datetime, timezone
from pathlib import Path
from queue import SimpleQueue
from threading import Thread

import numpy as np
from controller import DI, DO, DT
from kinematics import fk, pose

HEADER = [
    "utc",
    "tick",
    "sim_s",
    "cycle_id",
    "cycle_active_s",
    "state",
    "source_line",
    "estop",
    "pressure_fault",
    "timeout_fault",
    "override_pct",
    "held",
    "placed",
    "diagnostic_R3",
    *[f"J{i}_deg" for i in range(1, 7)],
    "X_mm",
    "Y_mm",
    "Z_mm",
    "W_deg",
    "P_deg",
    "R_deg",
    *DI,
    *DO,
]


def snapshot(cell):
    return (
        datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        cell.ticks,
        round(cell.ticks * DT, 3),
        cell.cycle,
        round(cell.cycle_ticks * DT, 3),
        cell.state,
        cell.line,
        int(cell.estop),
        int(cell.drop_fault),
        int(cell.timeout_fault),
        round(cell.override * 100),
        int(cell.held is not None),
        int(cell.placed),
        cell.reg[3],
        *np.round(np.rad2deg(cell.q), 5),
        *np.round(pose(fk(cell.q)), 5),
        *(int(cell.di(i)) for i in range(1, 7)),
        *map(int, cell.outputs[1:]),
    )


class Recorder:
    def __init__(self, directory):
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.path = Path(directory) / f"cell_{stamp}.csv"
        self.queue = SimpleQueue()
        self.error = ""
        self.thread = Thread(target=self._write, daemon=True, name="CSV writer")
        self.thread.start()

    def offer(self, row):
        if not self.error:
            self.queue.put(row)

    def _write(self):
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.path.open("x", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(HEADER)
                f.flush()
                while (row := self.queue.get()) is not None:
                    writer.writerow(row)
                    if row[1] % 25 == 0:
                        f.flush()
        except OSError as exc:
            self.error = str(exc)

    def close(self):
        self.queue.put(None)
        self.thread.join()
