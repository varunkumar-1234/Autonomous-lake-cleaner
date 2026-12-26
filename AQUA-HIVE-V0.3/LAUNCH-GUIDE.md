# Run and independently verify AQUA-HIVE

The release contains the Windows launcher, the V0.1 and V0.2 source it needs, and the case evidence used by the verification checks. Extract the ZIP first. Keep **Run-AQUA-HIVE.cmd** beside the three version folders. Run from any writable Windows folder, including one with spaces in its name.

## Launch on Windows

Each version folder has its own double-click launcher named **Run-AQUA-HIVE-V0.1.cmd**, **Run-AQUA-HIVE-V0.2.cmd**, or **Run-AQUA-HIVE-V0.3.cmd**. V0.1 needs Windows Python 3. V0.2 and V0.3 use the configured Ubuntu 24.04 WSL2 environment. The root **Run-AQUA-HIVE.cmd** runs the complete cross-version reproduction.

A GitHub source checkout regenerates V0.1 replay data before running its checks. In `verify` mode, the source checkout loads the archived 3D qualification JSON because the full raw OpenFOAM case folders are not hosted there; the downloadable full ZIP recomputes that status from its included cases. Running `all` rebuilds new CFD diagnostics in either location.

Double-click **Run-AQUA-HIVE.cmd**. It uses Ubuntu 24.04 in WSL2 and the **aqua-sim** account installed on this machine. The window prints a timestamped output folder under **AQUA-HIVE-V0.3/runs**. It runs the verification suites, the depth-averaged matrix, the original V0.1 batch, the V0.2 geometry and CFD cases, and the three-dimensional startup diagnostics. The long 3D cases start when the startup, mesh, and time-step force checks pass. Numerical qualification failure leaves the completed outputs and returns code 3.

The same file accepts these modes from a Command Prompt opened in the extracted folder.

Observed runs from clean extractions, including the root launcher's numerical-gate exit, are recorded in **LAUNCHER-VALIDATION.md**.

~~~bat
Run-AQUA-HIVE.cmd verify
Run-AQUA-HIVE.cmd pilot
Run-AQUA-HIVE.cmd depth
Run-AQUA-HIVE.cmd reproduce
Run-AQUA-HIVE.cmd all
~~~

| Mode | Work performed |
| --- | --- |
| **verify** | Runs software and saved-artifact checks across V0.1, V0.2, and V0.3. Writes the released 3D qualification record. |
| **pilot** | Runs the checks and rebuilds one original four-second, 3D fixed-hull OpenFOAM case. |
| **depth** | Solves the separately labeled 180-second depth-averaged hardware, fleet-size, and refinements. Also exercises 12 USVs across the six layouts. |
| **reproduce** or **all** | Rebuilds the original cases and reruns the new numerical diagnostics. Uses the gates before opening the 180-second three-dimensional cases. |

For a first independent check, run `Run-AQUA-HIVE.cmd pilot`. It runs the 21 regression checks and rebuilds a four-second OpenFOAM case. A successful pilot prints its output path and the completed physical time. The full run performs additional numerical qualification and writes its outcome to **3d-qualification.json**.

The launcher runs Linux solver processes as an ordinary user and does not install software or change the Windows execution policy. Closing its console interrupts the current run. Use the logs or rerun a single case in a new folder when isolating a failure.

## Dependencies on another Windows machine

Install WSL2 with Ubuntu 24.04. Use the official OpenCFD package repository and install the development tools so case-defined boundary conditions and the USV actuator library can build. The 3D diagnoses here used **2606.0~rc2-1**. Keep the same package revision when checking numerical reproducibility.

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

In Ubuntu, create the account used by the launcher if it is absent. You can also use the manual launch command below with your own ordinary WSL account.

~~~bash
sudo adduser --disabled-password --gecos '' aqua-sim
sudo apt-get update
sudo apt-get install python3 python3-numpy build-essential time curl
~~~

Follow the signed repository installation from OpenCFD, then install **openfoam2606-default**. ROS 2 Jazzy and ParaView are for the robot interface loopback and replay. The provided **AQUA-HIVE-V0.2/bootstrap_ros.sh** reproduces that Linux setup. For a machine with a differently named WSL distribution or user, open the extracted Windows folder in a terminal and substitute the two names in the command.

~~~powershell
wsl -d Ubuntu-24.04 -u aqua-sim --exec python3 -B AQUA-HIVE-V0.3/pipeline.py verify
~~~

[OpenFOAM packages](https://www.openfoam.com/download/release-history) · [Ubuntu on WSL](https://documentation.ubuntu.com/wsl/)

## Verify without the launcher

From Ubuntu, change directory to the extracted release root. Each command creates a new output directory.

~~~bash
python3 -B AQUA-HIVE-V0.1/verify.py
python3 -B AQUA-HIVE-V0.2/verify.py
python3 -B AQUA-HIVE-V0.3/checks.py
python3 -B AQUA-HIVE-V0.3/checks.py --runs AQUA-HIVE-V0.3/runs
python3 -B AQUA-HIVE-V0.1/run.py batch --out manual/v01

bash AQUA-HIVE-V0.2/build_foam.sh
python3 -B AQUA-HIVE-V0.3/stabilize.py manual/three-input --variant extended-geometric --duration .12 --interpolation cellVolumeWeight
bash AQUA-HIVE-V0.2/run_overset.sh manual/three-input manual/three-result

python3 -B AQUA-HIVE-V0.3/basin_run.py manual/depth-hardware --matrix hardware
python3 -B AQUA-HIVE-V0.3/basin_run.py manual/depth-fleet --matrix fleet
~~~

Open **AQUA-HIVE-V0.1/results/playback.html** in a browser for the original surface replay. Open **AQUA-HIVE-V0.2/artifacts/vessel/WAM-V-AQUA.FCStd** in FreeCAD for the vessel assembly. The geometric generator and native FreeCAD export code are in V0.2. To regenerate native CAD, run **freecad_export.py** with compatible FreeCAD Python modules on the Python path. The CFD pipeline regenerates the matching hull STL and Gazebo geometry. To inspect the released three-vessel field, find **background/basin.foam** under **AQUA-HIVE-V0.3/runs/diagnostic-volume-startup-retry/result** or **diagnostic-volume-extended/result** and open it in ParaView. These run folders are not in Git: the startup retry is in **AQUA-HIVE-V0.3-Reproducible-Suite.zip** and the extended run is in **AQUA-HIVE-V0.3-Supplementary-Data.zip**. The V0.3 **checks.py** also reads V0.2 artifacts that only the Reproducible Suite contains, so run it from an extracted suite rather than a Git checkout. Load **U**, **p_rgh**, **alpha.water**, and **zoneID**, then select the 0.12 s time. The original V0.2 field snapshots and native replay are in its separate archive.

Read **3d-qualification.json** and the solver logs. A 3D run needs a normal solver **End**, its requested physical end time, and the controller exchange and force-refinement checks. A process exit code alone is insufficient. For the depth-averaged experiments, check **comparison.csv**, **end-field.npz**, and the vessel and debris journals. These outputs exercise the controller on solved depth-averaged water flow. A held-out 3D solution is required for the requested fleet calibration.

The saved ParaView camera and subsurface velocity slice are in **runs/evidence/three-usv-velocity.pvsm**. Its color range is 0–0.25 m/s and can be rescaled to inspect faster flow. The state stores the data path relative to the extracted release root: **AQUA-HIVE-V0.3/runs/diagnostic-volume-startup-retry/result/background/basin.foam**. Start ParaView or **pvpython** from that root, or choose **Search files under specified directory** in the Load State dialog and select the root. The short pump and baffle cases have their own **background/basin.foam** files for viewing the 0.025 s hardware fields.

## Numerical scope

OpenFOAM solves the original air–water volume-of-fluid (VOF) model. The independent depth-integrated model solves the conservative shallow-water momentum and depth equations with a Rusanov numerical flux and local CFL step selection. Its baffles block selected horizontal cell faces for the entire depth. The nozzles are distributed water and momentum sources. Its vessels have planar motion and use the V0.2 contact model. These assumptions preclude using it to qualify the original 3D model, resolve a submerged jet profile, or validate the effect of actual partially submerged baffles.
