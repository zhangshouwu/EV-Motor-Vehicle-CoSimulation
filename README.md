# EV Motor–Vehicle Co-Simulation

[中文说明](README_CN.md)

This project implements closed-loop co-simulation of a permanent magnet synchronous motor (PMSM) and electric vehicle dynamics in MATLAB, using the 2020 Nissan LEAF as a reference vehicle. The motor, drivetrain, vehicle dynamics and vehicle controller are coupled to investigate how road conditions, vehicle loads and motor faults affect motor torque, speed, current, flux and power losses, and how these changes translate into vehicle speed, acceleration, tire forces and path-tracking performance. A Python desktop interface automates parameter configuration, MATLAB execution, batch simulation, data processing, dynamic visualization and 3D vehicle video generation.

## Example results

![Vehicle dynamics](examples/Fig_2.png)

![Motor dynamics](examples/Fig_3.png)

## Scenarios

| Case | Description | Lateral RMSE (m) |
|---|---|---:|
| A | Normal | 0.3067 |
| B | Hill, heavy load, low grip | 0.0966 |
| C | Torque loss and control delay | 0.4012 |
| D | 15% demagnetization | 0.3064 |

All four archived cases passed the configured numerical checks (24,001 samples per case). See [validation results](examples/validation.json). RMSE alone is not a fair ranking when traveled distances differ.

## Run on Windows

Install licensed MATLAB, a compatible Python version, and MATLAB Engine for Python following the instructions for your MATLAB release. Tkinter must be available.

```powershell
python -m pip install -r requirements.txt
python app_v75_final.py
```

Select the Python interpreter containing MATLAB Engine and run the desired scenarios. Alternatively:

```powershell
python sim_worker_v75_NissanLeaf2020_R1.py --limit 4
```

Results are saved under `results/V75_Final/<timestamp>/`. To render an existing run:

```powershell
python V75_Render3D_RealisticEV.py --scenario A --data-dir "results/V75_Final/<timestamp>"
```

## Implementation

- `ev_run_v75_NissanLeaf2020_R1.m`: coupled MATLAB simulation.
- `v4_*.m`: Frenet feedback, speed and current control, path projection.
- `V74_LoadConfig.m`, `V71_DefaultParams.m`: configuration and defaults.
- `app_v75_final.py`: bilingual engineering interface.
- `sim_worker_v75_NissanLeaf2020_R1.py`: MATLAB Engine orchestration.
- `result_dashboard.py`: dynamic visualization.
- `V75_Render3D_RealisticEV.py`: CSV-driven video rendering.
- `validate_results.py`: numerical checks.

## Scope

The current runnable model uses MATLAB functions, not a supplied Simulink model. The integrated controller is Frenet feedback; PMSM is the only integrated motor type. External controller import stores files for future adapter development. The generic PMSM is not an identified Nissan EM57 model. Load transfer is quasi-static; battery SOC is reserved, not a validated battery model. Numerical checks are not real-vehicle validation. The validator assumes the default scenario masses and time grid; custom configurations may require adapting the checks. Automated narrative reporting is excluded. No video file was present in the source archive; videos can be generated from simulation CSVs.

Vehicle reference metadata in the configuration attributes geometry and CG to NHTSA measurements and drivetrain specifications to Nissan's 2020 press kit; original source documents are not bundled.
