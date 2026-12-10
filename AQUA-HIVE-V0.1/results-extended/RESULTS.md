# AQUA-HIVE V0.1 extended scenarios

Each scenario runs its listed obstacles, failures or outages and a **nominal** control with the same debris layout, seeds and fleet but none of those features. All model coefficients are the uncalibrated V0.1 defaults, so the differences show how the controller copes, not field performance.

| Scenario | Fleet | Nominal recovery | With feature | Change (points) | Mean energy with feature |
| --- | ---: | ---: | ---: | ---: | ---: |
| S07 Island between debris and collector | 1 | 36.5% | 31.8% | -4.7 | 16.43 Wh |
| S07 Island between debris and collector | 3 | 67.6% | 65.9% | -1.8 | 36.79 Wh |
| S07 Island between debris and collector | 5 | 87.1% | 82.9% | -4.1 | 53.26 Wh |
| S07 Island between debris and collector | 8 | 97.1% | 97.1% | +0.0 | 73.08 Wh |
| S07 Island between debris and collector | 12 | 98.2% | 98.8% | +0.6 | 80.65 Wh |
| S08 Pier and pontoon at the shore | 1 | 28.4% | 25.2% | -3.2 | 16.22 Wh |
| S08 Pier and pontoon at the shore | 3 | 49.7% | 43.9% | -5.8 | 35.68 Wh |
| S08 Pier and pontoon at the shore | 5 | 58.1% | 59.4% | +1.3 | 50.54 Wh |
| S08 Pier and pontoon at the shore | 8 | 81.3% | 77.4% | -3.9 | 71.77 Wh |
| S08 Pier and pontoon at the shore | 12 | 83.9% | 88.4% | +4.5 | 80.32 Wh |
| S09 Vessel failures among multiple clusters | 1 | 65.6% | 26.7% | -38.9 | 8.45 Wh |
| S09 Vessel failures among multiple clusters | 3 | 100.0% | 86.1% | -13.9 | 22.60 Wh |
| S09 Vessel failures among multiple clusters | 5 | 100.0% | 98.9% | -1.1 | 30.09 Wh |
| S09 Vessel failures among multiple clusters | 8 | 100.0% | 100.0% | +0.0 | 43.29 Wh |
| S09 Vessel failures among multiple clusters | 12 | 100.0% | 100.0% | +0.0 | 54.49 Wh |
| S10 Communication outages | 1 | 40.6% | 40.0% | -0.6 | 16.34 Wh |
| S10 Communication outages | 3 | 68.3% | 57.2% | -11.1 | 36.46 Wh |
| S10 Communication outages | 5 | 88.9% | 85.0% | -3.9 | 56.00 Wh |
| S10 Communication outages | 8 | 96.7% | 93.3% | -3.3 | 76.54 Wh |
| S10 Communication outages | 12 | 99.4% | 98.9% | -0.6 | 91.16 Wh |

## Not run

These scenarios need physical values that are unknown in this project. They run once a parameter file that names its source supplies them with **--params**.

- **S11 Submerged and re-sinking debris**: S11 needs values that are unknown in this project (vertical: water_depth_m, rise_velocity_m_s, resink_rate_s_inv, resink_depth_m, bed_release_rate_s_inv). Supply them with --params FILE; the file must name its source.
- **S12 Combined obstacles, faults and physics**: S12 needs values that are unknown in this project (vertical: water_depth_m, rise_velocity_m_s, resink_rate_s_inv, resink_depth_m, bed_release_rate_s_inv; sensor_model: range_m, detection_probability, sigma_m, false_alarms_per_scan; power_curves: propulsion, jet, collector). Supply them with --params FILE; the file must name its source.
