"""Check the optional V0.1 extensions and that S01-S06 still reproduce the committed results.

Tests that exercise the vertical, sensor-table and power-curve code paths use SYNTHETIC values chosen only to
make the expected answer easy to compute. They are not measurements and must not be used as model inputs.
"""
from __future__ import annotations

import copy
import csv
import json
import math
import tempfile
import unittest
from pathlib import Path

from features import Circle, Rectangle, Table, check_required, line_blocked, load_extensions, push_out
from model import Simulation, Vessel, load_case
from run import DEFAULTS, EXTENSIONS, HERE, SCENARIOS, csv_text, nominal, scenario_paths, trial

MATERIALS = ("PP", "LDPE", "HDPE", "PS", "PET", "PVC")
SYNTHETIC_SOURCE = "SYNTHETIC TEST VALUES: not measurements, used only to exercise code paths"


def per_material(value):
    return {material: value for material in MATERIALS}


def synthetic(rise=0.0, resink=0.0, release=0.0, depth=2.0, resink_depth=0.5,
              detection=(1.0, 1.0), sigma=(0.0, 0.0), false_alarms=0.0, propulsion_w=50.0):
    return {
        "vertical": {"water_depth_m": depth, "rise_velocity_m_s": per_material(rise),
                     "resink_rate_s_inv": per_material(resink), "resink_depth_m": resink_depth,
                     "bed_release_rate_s_inv": per_material(release)},
        "sensor_model": {"range_m": [0, 21], "detection_probability": list(detection), "sigma_m": list(sigma),
                         "false_alarms_per_scan": false_alarms},
        "power_curves": {"propulsion": {"speed_m_s": [0, 2], "power_w": [propulsion_w, propulsion_w]},
                         "jet": {"speed_m_s": [0, 1], "power_w": [10, 10]},
                         "collector": {"inflow_m_s": [0, 1], "power_w": [5, 5]}},
    }


def case(scenario_id, **values):
    model, scenario = load_case(DEFAULTS, SCENARIOS / f"{scenario_id}.json")
    model["extensions"] = load_extensions(EXTENSIONS)
    if values:
        for key, block in synthetic(**values).items():
            model["extensions"][key] = block
    return model, scenario


def run_all(sim, dt=0.25, duration=180, sample=2):
    return list(sim.run(dt, duration, sample))


class BaselineChecks(unittest.TestCase):
    def test_scenario_suites_are_separate(self):
        self.assertEqual([p.stem for p in scenario_paths(False)], [f"S0{i}" for i in range(1, 7)])
        self.assertEqual([p.stem for p in scenario_paths(True)], ["S07", "S08", "S09", "S10", "S11", "S12"])

    def test_baseline_trials_match_committed_rows(self):
        with (HERE / "results" / "trials.csv").open(newline="", encoding="utf-8") as source:
            reader = csv.reader(source)
            header = next(reader)
            committed = {(r[0], r[2], r[3], r[4]): r for r in reader}
        for scenario_id, size, jets in (("S03", 5, True), ("S05", 12, True), ("S01", 0, False), ("S06", 5, False)):
            model, scenario = load_case(DEFAULTS, SCENARIOS / f"{scenario_id}.json")
            seed = scenario["replica_seeds"][1]
            row = trial(model, scenario, size, seed, jets)[2]
            produced = next(csv.reader([csv_text([row], header).splitlines()[1]]))
            self.assertEqual(produced, committed[scenario_id, str(size), row["mode"], str(seed)], scenario_id)

    def test_baseline_ignores_supplied_parameters(self):
        model, scenario = load_case(DEFAULTS, SCENARIOS / "S03.json")
        plain = trial(model, scenario, 5, scenario["seed"], True)
        model["extensions"] = synthetic(rise=0.1, false_alarms=3)
        loaded = trial(model, scenario, 5, scenario["seed"], True)
        self.assertEqual(plain[1], loaded[1])
        self.assertEqual(plain[2], loaded[2])


class GeometryChecks(unittest.TestCase):
    def test_circle(self):
        circle = Circle((0, 0), 2)
        self.assertAlmostEqual(circle.distance((3, 4)), 3)
        self.assertAlmostEqual(circle.distance((0, 0)), -2)
        self.assertTrue(circle.blocks((-5, 0), (5, 0)))
        self.assertFalse(circle.blocks((-5, 2), (5, 2)))  # tangent only
        self.assertFalse(circle.blocks((-5, 3), (5, 3)))
        moved = push_out((0.5, 0), [circle], 0.3)
        self.assertAlmostEqual(circle.distance(moved), 0.3)

    def test_rectangle(self):
        box = Rectangle((0, 0), (4, 2))
        self.assertAlmostEqual(box.distance((5, 1)), 1)
        self.assertAlmostEqual(box.distance((2, 1.5)), -0.5)
        self.assertAlmostEqual(box.distance((7, 6)), 5)
        self.assertEqual(box.normal((2, 1.5)), (0.0, 1.0))
        self.assertTrue(box.blocks((-1, 1), (5, 1)))
        self.assertFalse(box.blocks((-1, 2), (5, 2)))  # along an edge
        self.assertFalse(box.blocks((-1, 3), (5, 3)))
        self.assertTrue(box.blocks((1, 1), (1, 1)))  # a point inside
        self.assertAlmostEqual(box.distance(push_out((2, 1.5), [box], 0.2)), 0.2)

    def test_table_refuses_extrapolation(self):
        table = Table([0, 1, 3], [0, 10, 30], "t")
        self.assertAlmostEqual(table(2), 20)
        with self.assertRaises(ValueError):
            table(3.5)
        with self.assertRaises(ValueError):
            Table([0, 0], [1, 2], "t")


class ObstacleChecks(unittest.TestCase):
    def test_debris_and_vessels_stay_out_of_obstacles(self):
        for scenario_id in ("S07", "S08"):
            model, scenario = case(scenario_id)
            sim = Simulation(model, scenario, 12, scenario["replica_seeds"][2])
            radius = model["vessels"]["radius_m"]
            for frame in run_all(sim, sample=0.25):
                for _, x, y, *_ in frame["debris"]:
                    self.assertGreaterEqual(min(o.distance((x, y)) for o in sim.obstacles), -1e-9)
                for _, x, y, *_ in frame["vessels"]:
                    self.assertGreaterEqual(min(o.distance((x, y)) for o in sim.obstacles), radius - 1e-6)

    def test_island_blocks_sensing_and_jets(self):
        model, scenario = case("S07")
        sim = Simulation(model, scenario, 1, scenario["seed"])
        model_open, scenario_open = case("S07")
        scenario_open.pop("obstacles")
        open_sim = Simulation(model_open, scenario_open, 1, scenario["seed"])
        for s in (sim, open_sim):
            s.vessels[0].position = (30.0, 17.0)
            s.vessels[0].jet = (1.0, 0.0)
            for p in s.particles:
                p.position = (42.0, 17.0)  # directly behind the island from the vessel
            s.model = copy.deepcopy(s.model)
            s.model["sensor"]["miss_probability"] = 0.0
            s.observe()
        self.assertEqual(sim.detections, 0)
        self.assertEqual(open_sim.detections, len(open_sim.particles))
        behind = (42.0, 17.0)
        self.assertEqual(sim.flow_at(behind, sim.vessels), sim.flow_at(behind, []))
        self.assertNotEqual(open_sim.flow_at(behind, open_sim.vessels), open_sim.flow_at(behind, []))

    def test_vessel_start_inside_obstacle_is_rejected(self):
        model, scenario = case("S07")
        scenario = copy.deepcopy(scenario)
        scenario["obstacles"] = [{"circle": {"center_m": model["vessels"]["start_positions_m"][0], "radius_m": 1}}]
        with self.assertRaises(ValueError):
            Simulation(model, scenario, 1, scenario["seed"])


class FailureChecks(unittest.TestCase):
    def test_failure_schedule(self):
        model, scenario = case("S09")
        sim = Simulation(model, scenario, 5, scenario["seed"])
        stopped_at = None
        for frame in run_all(sim, sample=0.25):
            t = frame["t"]
            vessel0 = frame["vessels"][0]
            vessel1 = frame["vessels"][1]
            if t > 40:
                stopped_at = stopped_at or vessel0[1:3]
                self.assertEqual(vessel0[1:3], stopped_at)
                self.assertEqual(vessel0[5:7], (0.0, 0.0))
                self.assertEqual(vessel0[7], "failed")
            if t > 60:
                self.assertEqual(vessel1[5:7], (0.0, 0.0))
        self.assertEqual(sim.metrics()["failed_vessels"], 1)
        sim.time = 50
        self.assertFalse(sim.can_sense(sim.vessels[2]))
        sim.time = 130
        self.assertTrue(sim.can_sense(sim.vessels[2]))

    def test_stopped_vessel_draws_no_energy(self):
        model, scenario = case("S09")
        scenario = copy.deepcopy(scenario)
        scenario["failures"] = [{"vessel": 0, "mode": "stopped", "time_s": 0}]
        sim = Simulation(model, scenario, 1, scenario["seed"])
        run_all(sim)
        self.assertEqual(sim.propulsion_wh, 0)
        self.assertEqual(sim.jet_wh, 0)
        self.assertEqual(sim.distance, 0)

    def test_failures_for_absent_vessels_are_ignored(self):
        model, scenario = case("S09")
        sim = Simulation(model, scenario, 1, scenario["seed"])
        self.assertEqual(len(sim.schedule.failures), 1)


class OutageChecks(unittest.TestCase):
    def test_offline_vessels_keep_their_plan_and_stop_reporting(self):
        model, scenario = case("S10")
        sim = Simulation(model, scenario, 5, scenario["seed"])
        plans = {}
        detections = {}
        # Read live state while the generator runs, not after it finishes.
        for frame in sim.run(0.25, 180, 1):
            t = frame["t"]
            plans[t] = [(v.target, v.aim) for v in sim.vessels]
            detections[t] = sim.detections
        window = [t for t in plans if 30 <= t < 75]
        for t in window:
            self.assertEqual(plans[t], plans[30])
            self.assertEqual(detections[t], detections[30])
        self.assertGreater(detections[100], detections[74])


class VerticalChecks(unittest.TestCase):
    def test_s11_refuses_unknown_parameters(self):
        model, scenario = case("S11")
        with self.assertRaisesRegex(ValueError, "unknown in this project"):
            Simulation(model, scenario, 5, scenario["seed"])

    def test_ascent_time_matches_depth_over_rise_velocity(self):
        model, scenario = case("S11", rise=0.05, depth=2.0)
        sim = Simulation(model, scenario, 0, scenario["seed"])
        mid = [p for p in sim.particles if p.state == "submerged"]
        self.assertTrue(mid)
        self.assertTrue(all(math.isclose(p.depth, 1.0) for p in mid))
        times = {}
        for frame in run_all(sim, sample=0.25):
            for identifier, depth, state in frame["debris_vertical"]:
                if state == "surface" and identifier not in times:
                    times[identifier] = frame["t"]
        for p in mid:
            self.assertAlmostEqual(times[p.identifier], 1.0 / 0.05, delta=0.25 + 1e-9)
        # Bed debris rises only after release; with no release it stays put.
        bed = [p for p in sim.particles if p.state == "bed"]
        self.assertTrue(bed)
        self.assertEqual(sim.release_events, 0)

    def test_sinking_debris_reaches_and_stays_on_bed(self):
        model, scenario = case("S11", rise=-0.1, depth=2.0)
        sim = Simulation(model, scenario, 3, scenario["seed"])
        start = {p.identifier: p.position for p in sim.particles if p.state == "bed"}
        run_all(sim)
        metrics = sim.metrics()
        surface_start = sum(1 for item in scenario["initial_debris"] if not item.get("depth_fraction"))
        self.assertEqual(metrics["end_bed"] + metrics["captured"] + metrics["end_surface"], len(sim.particles))
        self.assertEqual(metrics["end_submerged"], 0)
        self.assertLessEqual(metrics["end_surface"] + metrics["captured"], surface_start)
        for p in sim.particles:
            if p.identifier in start:
                self.assertEqual(p.position, start[p.identifier])

    def test_submerged_debris_is_not_sensed_or_captured(self):
        model, scenario = case("S11", depth=2.0)
        sim = Simulation(model, scenario, 12, scenario["seed"])
        below = {p.identifier for p in sim.particles if p.state != "surface"}
        for p in sim.particles:
            if p.identifier in below:
                p.position = sim.collector
        run_all(sim)
        self.assertTrue(all(sim.particles[i].captured_at is None for i in below))
        self.assertTrue(below.isdisjoint(sim.tracks))

    def test_resink_and_release_events_conserve_debris(self):
        model, scenario = case("S11", rise=0.2, resink=0.05, release=0.05, depth=2.0)
        sim = Simulation(model, scenario, 5, scenario["seed"])
        for frame in run_all(sim, sample=1):
            states = [s for _, _, s in frame["debris_vertical"]]
            self.assertEqual(len(states), len(sim.particles))
            self.assertTrue(set(states) <= {"surface", "submerged", "bed"})
        metrics = sim.metrics()
        self.assertGreater(metrics["resink_events"], 0)
        self.assertGreater(metrics["bed_release_events"], 0)
        self.assertEqual(metrics["captured"] + metrics["end_surface"] + metrics["end_submerged"] + metrics["end_bed"],
                         len(sim.particles))


class SensorTableChecks(unittest.TestCase):
    def scenario(self, **values):
        model, scenario = case("S01")
        scenario = copy.deepcopy(scenario)
        scenario["requires"] = ["sensor_model"]
        for key, block in synthetic(**values).items():
            model["extensions"][key] = block
        return model, scenario

    def test_perfect_and_blind_sensors(self):
        model, scenario = self.scenario(detection=(1, 1), sigma=(0, 0))
        sim = Simulation(model, scenario, 12, scenario["seed"])
        sim.observe()
        self.assertGreater(sim.detections, 0)
        self.assertEqual(sim.detections, sim.visible_opportunities)
        for identifier, track in sim.tracks.items():
            self.assertEqual(track.position, sim.particles[identifier].position)
        model, scenario = self.scenario(detection=(0, 0))
        sim = Simulation(model, scenario, 12, scenario["seed"])
        sim.observe()
        self.assertEqual(sim.detections, 0)

    def test_false_alarm_rate(self):
        model, scenario = self.scenario(detection=(0, 0), false_alarms=2.0)
        sim = Simulation(model, scenario, 3, scenario["seed"])
        scans = 2000
        for step in range(scans):
            sim.time = float(step)
            sim.observe()
        self.assertAlmostEqual(sim.false_alarm_count / scans, 2.0, delta=0.15)
        self.assertTrue(all(identifier >= 1_000_000 for identifier in sim.tracks))


class PowerCurveChecks(unittest.TestCase):
    def test_flat_curves_integrate_exactly(self):
        model, scenario = case("S01")
        scenario = copy.deepcopy(scenario)
        scenario["requires"] = ["power_curves"]
        model["extensions"]["power_curves"] = synthetic(propulsion_w=50.0)["power_curves"]
        sim = Simulation(model, scenario, 3, scenario["seed"], jets=False)
        run_all(sim)
        self.assertAlmostEqual(sim.propulsion_wh, 3 * 50.0 * 180 / 3600, places=9)
        self.assertAlmostEqual(sim.pump_wh, 5.0 * 180 / 3600, places=9)

    def test_curve_must_cover_operating_range(self):
        model, scenario = case("S01")
        scenario = copy.deepcopy(scenario)
        scenario["requires"] = ["power_curves"]
        curves = synthetic()["power_curves"]
        curves["propulsion"] = {"speed_m_s": [0, 1], "power_w": [1, 2]}
        model["extensions"]["power_curves"] = curves
        with self.assertRaisesRegex(ValueError, "must cover"):
            Simulation(model, scenario, 1, scenario["seed"])


class ParameterFileChecks(unittest.TestCase):
    def write(self, folder, content):
        path = Path(folder) / "params.json"
        path.write_text(json.dumps(content), encoding="utf-8")
        return path

    def test_parameter_files_must_name_a_source(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ValueError, "source"):
                load_extensions(EXTENSIONS, [self.write(folder, synthetic())])
            with self.assertRaisesRegex(ValueError, "unknown parameter blocks"):
                load_extensions(EXTENSIONS, [self.write(folder, {"source": "x", "other": {}})])

    def test_supplied_values_enable_s12_and_runs_are_deterministic(self):
        with tempfile.TemporaryDirectory() as folder:
            values = synthetic(rise=0.05, resink=0.01, release=0.01, detection=(0.9, 0.5), sigma=(0.1, 0.4),
                               false_alarms=0.2)
            values["source"] = SYNTHETIC_SOURCE
            extensions = load_extensions(EXTENSIONS, [self.write(folder, values)])
        model, scenario = load_case(DEFAULTS, SCENARIOS / "S12.json")
        model["extensions"] = extensions
        check_required(model, scenario)
        first = trial(model, scenario, 5, scenario["seed"], True)
        second = trial(model, scenario, 5, scenario["seed"], True)
        self.assertEqual(first[1], second[1])
        self.assertEqual(first[2], second[2])
        self.assertEqual(extensions["_sources"][0]["source"], SYNTHETIC_SOURCE)

    def test_nominal_control_strips_only_features(self):
        _, scenario = case("S12")
        control = nominal(scenario)
        for key in ("obstacles", "failures", "comms_outages", "requires"):
            self.assertNotIn(key, control)
        self.assertEqual([d["xy_m"] for d in control["initial_debris"]],
                         [d["xy_m"] for d in scenario["initial_debris"]])
        self.assertFalse(any("depth_fraction" in d for d in control["initial_debris"]))


if __name__ == "__main__":
    unittest.main(verbosity=2)
