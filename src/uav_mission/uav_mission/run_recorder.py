"""Файлове журналювання одного запуску: події, телеметрія, карта, шляхи, підсумок."""
import csv
import json
from datetime import datetime
from pathlib import Path
from typing import List, Optional

import numpy as np

from uav_mission.geometry import Point
from uav_mission.grid_map import GridMap
from uav_mission.metrics import MissionMetrics, append_csv


class RunRecorder:
    def __init__(self, results_dir, scenario: str):
        self.results_dir = Path(results_dir)
        self.run_id = f"{datetime.now():%Y%m%d_%H%M%S}_{scenario}"
        self.run_dir = self.results_dir / "runs" / self.run_id
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._events = (self.run_dir / "events.log").open("w", encoding="utf-8")
        self._telemetry_file = (self.run_dir / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self._telemetry = csv.writer(self._telemetry_file)
        self._telemetry.writerow(["time_s", "state", "x_m", "y_m", "altitude_m", "speed_mps", "nearest_m"])
        self.paths: List[dict] = []
        self.targets: List[Point] = []

    def event(self, time_s: float, text: str) -> None:
        self._events.write(f"[{time_s:8.2f}] {text}\n")
        self._events.flush()

    def telemetry(self, *values) -> None:
        self._telemetry.writerow([f"{v:.3f}" if isinstance(v, float) else v for v in values])

    def path(self, time_s: float, points: List[Point]) -> None:
        self.paths.append({"time_s": time_s, "points": points})

    def finish(self, metrics: MissionMetrics, grid: Optional[GridMap]) -> None:
        if grid is not None:
            np.savez_compressed(self.run_dir / "map.npz", cells=grid.cells.astype(np.int8),
                                resolution=grid.resolution, origin=grid.origin)
        with (self.run_dir / "paths.json").open("w", encoding="utf-8") as stream:
            json.dump({"targets": self.targets, "paths": self.paths}, stream)
        append_csv(self.results_dir / "experiments.csv", {"run_id": self.run_id, **metrics.as_row()})
        self._events.close()
        self._telemetry_file.close()
