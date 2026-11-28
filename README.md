# EV Motor–Vehicle Co-Simulation Studio

[中文说明](README_CN.md)

A MATLAB–Python engineering platform for **integrated electric-motor and vehicle co-simulation**. The project connects a permanent-magnet synchronous motor (PMSM), drivetrain, vehicle dynamics and vehicle controller in one simulation workflow, using a 2020 Nissan LEAF configuration as the reference vehicle.

The key objective is to demonstrate how motor-side operating characteristics and performance changes translate into vehicle-level behavior under different road, load and fault conditions.

## 1. Software Overview

The Python desktop application provides simulation parameter configuration, MATLAB execution, multi-scenario management, result processing and visualization.

The interface supports English and Chinese, and its language can be customized to other languages according to user requirements.

| Input and Configuration Interface | Results Dashboard |
|---|---|
| ![Input Interface](assets/input_interface.png) | ![Results Dashboard](assets/results_dashboard.png) |

## 2. Vehicle Dynamics Analysis

Vehicle-level analysis includes reference and actual trajectories, lateral tracking error, vehicle speed and acceleration.

These results illustrate how the integrated motor–vehicle system responds under different operating conditions.

![Vehicle Dynamics](assets/Fig_2.png)

## 3. Motor Dynamics and Performance

The motor analysis covers electromagnetic torque, rotational speed, d-axis and q-axis currents, permanent-magnet flux and torque-speed operating characteristics.

![Motor Dynamics](assets/Fig_3.png)

Motor electrical input power, mechanical output power, copper losses and accumulated copper losses are also evaluated.

![Motor Power and Loss Analysis](assets/Fig_4.png)

## 4. Motor–Vehicle Coupling Analysis

A key contribution of this project is connecting motor operating characteristics to vehicle-level dynamics.

The coupled simulation examines the relationship between motor torque, front-axle driving force, axle loads and front-tire friction utilization.

![Motor and Vehicle Coupling](assets/Fig_5.png)

## 5. Fault and Operating Condition Analysis

Four representative scenarios are included:

- A: Normal operation
- B: Hill driving, heavy load and low tire-road grip
- C: Motor torque fault and control delay
- D: 15% permanent-magnet demagnetization

The following comparison illustrates changes in motor flux, d/q-axis currents, torque and copper losses.

![Motor Fault Comparison](assets/Fig_7.png)

### Archived Simulation Results

| Case | Scenario | Lateral RMSE (m) | Final Position (m) | Final Speed (km/h) |
|---|---|---:|---:|---:|
| A | Normal operation | 0.3067 | 504.81 | 89.41 |
| B | Hill, heavy load, low grip | 0.0966 | 320.07 | 87.86 |
| C | Torque fault and control delay | 0.4012 | 464.17 | 89.00 |
| D | 15% demagnetization | 0.3064 | 503.45 | 89.33 |

Each archived case contains 24,001 samples and passed the configured numerical checks.

The traveled distances differ between scenarios. In particular, Case B covers a shorter distance during the same simulation period. Therefore, RMSE alone should not be used to rank the four cases.

See [Validation Summary](validation_summary.md) for additional details.

## 6. 3D Vehicle Simulation Videos

The following videos are generated directly from simulation output data.

| Scenario | 3D Simulation Video |
|---|---|
| A — Normal Operation | [Watch MP4](assets/videos/V75_A_Normal_3D.mp4) |
| B — Hill, Heavy Load, Low Grip | [Watch MP4](assets/videos/V75_B_Hill_Load_LowGrip_3D.mp4) |
| C — Torque Fault and Delay | [Watch MP4](assets/videos/V75_C_TorqueFault_Delay_3D.mp4) |
| D — 15% Demagnetization | [Watch MP4](assets/videos/V75_D_Demag15_3D.mp4) |

## 7. Simulation Workflow

1. Configure vehicle, motor, road and simulation parameters.
2. Launch MATLAB motor–vehicle co-simulation from the Python application.
3. Execute selected operating scenarios.
4. Process simulation data and inspect engineering plots.
5. Generate 3D vehicle animations from simulation CSV data.

## 8. Technology and Source Code

**MATLAB**
- Motor–vehicle coupled simulation
- Motor and vehicle control functions
- Vehicle dynamics calculations

**Python**
- Bilingual desktop interface
- MATLAB execution orchestration
- Multi-scenario simulation
- Data processing and visualization
- 3D animation generation

| File | Description |
|---|---|
| `ev_run_v75_NissanLeaf2020_R1.m` | Main MATLAB co-simulation |
| `v4_*.m` | Vehicle, speed and current control functions |
| `V71_DefaultParams.m` | Default simulation parameters |
| `V74_LoadConfig.m` | Configuration loading |
| `app_v75_final.py` | Desktop application |
| `sim_worker_v75_NissanLeaf2020_R1.py` | Simulation orchestration |
| `result_dashboard.py` | Engineering results dashboard |
| `V75_Render3D_RealisticEV.py` | 3D vehicle rendering |
| `validate_results.py` | Numerical validation |

## 9. Installation and Execution

Requirements:
- MATLAB
- Compatible MATLAB Engine for Python
- Python with Tkinter
- Dependencies listed in `requirements.txt`

Install dependencies:

```powershell
python -m pip install -r requirements.txt
```

Launch the application:

```powershell
python app_v75_final.py
```

Run batch simulation:

```powershell
python sim_worker_v75_NissanLeaf2020_R1.py --limit 4
```

Simulation results are saved under:

```text
results/V75_Final/<timestamp>/
```

## Model Configuration and Scope

The current integrated workflow includes a MATLAB-function-based PMSM model, a Frenet-feedback vehicle controller and a Nissan LEAF reference-vehicle dynamics model.

The project focuses on demonstrating motor–drivetrain–vehicle co-simulation and engineering automation. PMSM is the currently integrated motor type. Other motor types and external controllers require corresponding model and interface integration.

The reference vehicle configuration is not a manufacturer-calibrated digital twin. Numerical checks on archived simulation data do not replace physical-vehicle validation.
