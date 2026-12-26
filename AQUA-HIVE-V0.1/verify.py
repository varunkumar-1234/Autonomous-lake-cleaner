"""Check model invariants and generated AQUA-HIVE results."""
from __future__ import annotations

import csv
import io
import json
import math
import re
import unittest
import xml.etree.ElementTree as ET
from collections import defaultdict
from zipfile import ZipFile

from model import Simulation, dbscan, load_case, separation
from run import DEFAULTS, HERE, SCENARIOS, trial

RESULTS = HERE / "results"


class ModelChecks(unittest.TestCase):
    def setUp(self):
        self.model, self.scenario = load_case(DEFAULTS, SCENARIOS / "S03.json")

    def test_dbscan_keeps_noise_and_recovers_border_point(self):
        labels = dbscan([(0, 0), (1, 0), (1.1, 0), (1.2, 0), (5, 0)], 1.01, 3)
        self.assertEqual(labels, [0, 0, 0, 0, -1])
        self.assertEqual(dbscan([(0, 0), (1, 0), (1.1, 0), (5, 0)], .92, 3), [-1] * 4)

    def test_swept_separation_detects_crossing(self):
        self.assertEqual(separation((-2, 0), (2, 0), (2, 0), (-2, 0)), 0)
        self.assertEqual(separation((0, 0), (0, 2), (1, 0), (1, 2)), 2)

    def test_ambient_advection_agrees_with_constant_velocity_solution(self):
        sim = Simulation(self.model, self.scenario, 0, self.scenario["seed"])
        particle = sim.particles[0]
        start = particle.position
        end_time = 8.0
        for _ in sim.run(.25, end_time, 2):
            pass
        expected = [start[axis] + end_time * particle.mobility *
                    self.model["domain"]["ambient_current_m_s"][axis] for axis in (0, 1)]
        for actual, exact in zip(particle.position, expected):
            self.assertAlmostEqual(actual, exact, places=10)

    def test_capture_limit_and_track_removal(self):
        sim = Simulation(self.model, self.scenario, 1, self.scenario["seed"])
        for particle in sim.particles:
            particle.position = sim.collector
        sim.observe()
        sim.transport(.25)
        self.assertEqual(sum(p.captured_at is not None for p in sim.particles), 0)
        sim.time = .25
        sim.transport(.25)
        caught = [p for p in sim.particles if p.captured_at is not None]
        self.assertEqual(len(caught), 1)
        self.assertEqual(caught[0].captured_at, .5)
        self.assertNotIn(caught[0].identifier, sim.tracks)

    def test_run_is_deterministic_and_respects_hull_exclusion(self):
        seed = self.scenario["seed"]
        _, frames_a, row_a = trial(self.model, self.scenario, 5, seed, True)
        _, frames_b, row_b = trial(self.model, self.scenario, 5, seed, True)
        self.assertEqual(frames_a, frames_b)
        self.assertEqual(row_a, row_b)
        self.assertGreaterEqual(row_a["minimum_separation_m"], 1.1)
        self.assertEqual(row_a["collision_pair_steps"], 0)


class ExportChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with (RESULTS / "trials.csv").open(newline="", encoding="utf-8") as source:
            cls.trials = list(csv.DictReader(source))

    def test_trajectory_accounting_matched_starts_and_controls(self):
        self.assertEqual(len(self.trials), 210)
        captures = defaultdict(dict)
        starts = {}
        with ZipFile(RESULTS / "trajectories.zip") as archive:
            self.assertEqual(len(archive.namelist()), len(self.trials))
            self.assertIsNone(archive.testzip())
            for row in self.trials:
                key = (row["scenario"], row["seed"])
                mode = row["mode"]
                member = f"fleet-{int(row['size']):02d}" if mode == "active-jets" else mode
                name = f"{key[0]}/{member}/seed-{key[1]}.csv"
                initial = []
                final_times = {}
                timestamps = set()
                with archive.open(name) as compressed:
                    data = csv.DictReader(io.TextIOWrapper(compressed, encoding="utf-8", newline=""))
                    for record in data:
                        if record["kind"] != "debris":
                            continue
                        time = float(record["time_s"])
                        timestamps.add(time)
                        self.assertIn(record["status"], ("surface", "captured"))
                        x, y = float(record["x_m"]), float(record["y_m"])
                        self.assertTrue(0 <= x <= 52 and 0 <= y <= 34)
                        if time == 0:
                            initial.append((record["id"], x, y, record["material"]))
                        elif time == float(row["duration_s"]) and record["status"] == "captured":
                            final_times[record["id"]] = float(record["captured_at_s"])
                self.assertEqual(timestamps, set(range(0, 181, 2)))
                self.assertEqual(len(final_times), int(row["captured"]))
                self.assertEqual(len(initial), int(row["particles"]))
                self.assertTrue(math.isclose(float(row["energy_wh"]),
                                             sum(float(row[field]) for field in ("propulsion_wh", "jets_wh", "pump_wh")),
                                             abs_tol=2e-6))
                self.assertEqual(starts.setdefault(key, initial), initial)
                if mode != "active-jets":
                    captures[key][mode] = final_times
        self.assertEqual(len(starts), 30)
        for controls in captures.values():
            self.assertEqual(controls["collector-only"], controls["jets-off"])

    def test_dashboard_and_chart_data(self):
        markup = (RESULTS / "playback.html").read_text(encoding="utf-8")
        embedded = re.search(r'<script id="data" type="application/json">(.*?)</script>', markup).group(1)
        cases = json.loads(embedded)
        self.assertEqual(len(cases), 42)
        for case in cases:
            self.assertEqual(len(case["frames"]), 91)
            count = sum(p[2] for p in case["frames"][-1][1])
            self.assertAlmostEqual(case["recovery"], 100 * count / 36, places=5)
        for name in ("recovery_by_fleet.svg", "energy_by_fleet.svg"):
            chart = ET.parse(RESULTS / name)
            ns = {"svg": "http://www.w3.org/2000/svg"}
            self.assertEqual(len(chart.findall(".//svg:polyline", ns)), 7)


if __name__ == "__main__":
    unittest.main(verbosity=2)
