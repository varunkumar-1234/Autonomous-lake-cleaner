"""Fabricated telemetry for all blocks. This is not a plant or hardware test."""
import json


def frames():
    for i in range(24):
        t = i / 10
        pause = i == 23
        lower_open = 2 <= i <= 8
        upper_open = 9 <= i <= 15
        pressure = 22_000 if 3 <= i <= 8 else 9_000 if 10 <= i <= 15 else 0
        frame = {
            "schema": 1, "now_s": t,
            "permit": {"stamp_s": t, "enabled": not pause, "e_stop": pause},
            "boats": {"usv-01": {
                "pose": {"stamp_s": t, "xy_m": [14,17], "velocity_m_s": [0,0], "yaw_rad": 0, "yaw_rate_rad_s": 0},
                "safety": {"stamp_s": t, "armed": True, "e_stop": False, "flooded": False,
                           "battery_v": 24, "nav_healthy": True, "obstacle_clear": True},
                "current": {"stamp_s": t, "velocity_m_s": [0,0]}
            }},
            "observations": [{"sensor_id": "bench-reference", "detection_id": str(i), "timestamp_s": t,
                              "east_m": 18.2, "north_m": 17, "sigma_m": .14,
                              "material": "plastic", "confidence": .96}],
            "sonar": [{
                "detection": {"sensor_id": "bench-sonar", "detection_id": str(i), "timestamp_s": t,
                              "horizontal_range_m": 5, "bearing_rad": .6,
                              "range_sigma_m": .2, "bearing_sigma_rad": .04},
                "pose": {"east_m": 14, "north_m": 17, "yaw_rad": 0, "timestamp_s": t}
            }],
            "collector": {"sensors": {"stamp_s": t, "flow_m3_s": .026 if i else 0., "intake_wet": True,
                                      "bin_mass_kg": .25 if i >= 8 else 0,
                                      "jammed": False, "estop": False,
                                      "interlock_ok": True, "gate_open": i >= 2}, "enable": not pause},
            "uplift": {
                "telemetry": {"timestamp_s": t, "lower_depth_m": 1.5, "upper_depth_m": .25,
                              "pressure_pa_gauge": pressure, "flow_m3_s": .00025 if pressure else 0.,
                              "motor_temp_c": 25, "interlock_ok": True, "surface_present": i >= 6,
                              "lower_valve_open": lower_open, "upper_valve_open": upper_open},
                "request": {"armed": True, "start": i == 1, "allow_upper": True}
            }
        }
        if i in (3, 5, 8):
            frame["collector"]["event"] = {"stamp_s": t, "item_id": "bench-basket-item",
                                           "kind": {3: "outer", 5: "inner", 8: "retained"}[i]}
        yield frame


if __name__ == "__main__":
    for frame in frames():
        print(json.dumps(frame, allow_nan=False))
