# EV Motor–Vehicle Co-Simulation

[中文说明](README_CN.md)

## Project overview

This project uses MATLAB to perform closed-loop co-simulation of a permanent magnet synchronous motor (PMSM) and electric-vehicle dynamics, using a 2020 Nissan LEAF vehicle configuration as the reference. The motor, drivetrain, vehicle dynamics and vehicle controller are connected in one simulation workflow.

The platform examines how road conditions, vehicle load and motor faults affect motor torque, speed, current, magnetic flux and power loss, and how these changes are reflected in vehicle speed, acceleration, tire forces and path-tracking behavior.

A Python desktop application supports parameter configuration, MATLAB execution, multi-scenario simulation, result processing, dynamic plots and 3D vehicle video generation from simulation CSV data.

## Simulation scenarios

| Case | Scenario | Lateral RMSE (m) |
|---|---|---:|
| A | Normal operation | 0.3067 |
| B | Hill, heavy load and low tire-road grip | 0.0966 |
| C | Motor torque fault and control delay | 0.4012 |
| D | 15% permanent-magnet demagnetization | 0.3064 |

The archived datasets contain 24,001 samples per case and passed the configured numerical checks. See the [archived simulation check summary](examples/validation_summary.md), which also lists final longitudinal position and final speed.

The traveled distances differ between cases. In particular, Case B covers a shorter distance in the same simulation window, so RMSE alone should not be used to rank the four cases.

## Main workflow

1. Configure vehicle, motor, road and simulation parameters in the Python desktop interface.
2. Launch the MATLAB motor–vehicle co-simulation.
3. Run the selected scenarios and save their output data.
4. Inspect time histories and engineering plots in the results dashboard.
5. Generate a 3D vehicle animation from the simulation CSV data.

## Technology

- **MATLAB:** motor–vehicle coupled simulation and control functions.
- **Python:** desktop interface, simulation orchestration, batch processing and data analysis.
- **Visualization:** dynamic engineering plots and 3D vehicle video rendering.

## Run on Windows

Requirements: MATLAB and a MATLAB Engine for Python version compatible with that MATLAB release; Python with Tkinter; and the packages listed in `requirements.txt`.

Install dependencies:

```powershell
python -m pip install -r requirements.txt
```

Launch the desktop application:

```powershell
python app_v75_final.py
```

Select the Python interpreter that has MATLAB Engine installed, configure the run and start the simulation.

The batch worker can also be launched from the command line:

```powershell
python sim_worker_v75_NissanLeaf2020_R1.py --limit 4
```

Results are saved under `results/V75_Final/<timestamp>/`.

To render a 3D video from an existing result folder:

```powershell
python V75_Render3D_RealisticEV.py --scenario A --data-dir "results/V75_Final/<timestamp>"
```

## Source-code map

| File | Purpose |
|---|---|
| `ev_run_v75_NissanLeaf2020_R1.m` | Main MATLAB motor–vehicle co-simulation |
| `v4_*.m` | Vehicle, speed and current control functions; path projection |
| `V71_DefaultParams.m`, `V74_LoadConfig.m` | Default parameters and configuration loading |
| `app_v75_final.py` | Bilingual desktop interface |
| `sim_worker_v75_NissanLeaf2020_R1.py` | MATLAB Engine orchestration and scenario execution |
| `result_dashboard.py` | Dynamic engineering results dashboard |
| `V75_Render3D_RealisticEV.py` | 3D vehicle animation and video rendering |
| `validate_results.py` | Numerical checks for simulation outputs |

## Model configuration

The published configuration integrates a MATLAB-function-based PMSM model, a Frenet-feedback vehicle controller and a Nissan LEAF reference-vehicle dynamics model. The currently integrated motor type is PMSM. The project demonstrates the motor–drivetrain–vehicle co-simulation workflow and Python-based engineering automation.

This is an engineering simulation demonstration. The reference vehicle configuration is not a manufacturer-calibrated digital twin, and numerical checks on archived simulation data are not a substitute for physical-vehicle validation.
