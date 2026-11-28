# 电动汽车电机—整车联合仿真平台

[English](README.md)

## 项目简介

本项目基于 MATLAB 建立永磁同步电机（PMSM）与电动汽车整车动力学的闭环联合仿真系统，以 2020 款 Nissan LEAF 的车辆参数配置作为参考对象，将电机、传动系统、整车动力学和车辆控制器连接到统一的仿真流程中。

平台用于研究道路条件、车辆负载及电机故障对电机转矩、转速、电流、磁链和功率损耗的影响，以及这些变化如何反映到车辆速度、加速度、轮胎受力和路径跟踪表现上。

同时，利用 Python 开发桌面操作界面，实现参数配置、MATLAB 自动调用、多工况仿真、结果处理、动态曲线展示及基于仿真 CSV 数据的三维车辆动画生成。

## 仿真工况

| 工况 | 工况说明 | 横向跟踪 RMSE（m） |
|---|---|---:|
| A | 正常运行 | 0.3067 |
| B | 坡道、重载、低附着 | 0.0966 |
| C | 电机转矩故障与控制时滞 | 0.4012 |
| D | 永磁体 15% 退磁 | 0.3064 |

已有四种工况的归档数据，每种工况包含 24,001 个采样点，并通过了当前配置的数值检查。具体数据见[仿真数据检查汇总](examples/validation_summary.md)，其中同时列出了末端纵向位置和末端车速。

四种工况的行驶距离并不相同，尤其 B 工况在相同仿真时间内行驶距离较短。因此，不能只根据 RMSE 对四种工况的跟踪性能进行简单排名。

## 主要工作流程

1. 在 Python 桌面界面中配置车辆、电机、道路及仿真参数。
2. 调用 MATLAB 执行电机—整车联合仿真。
3. 选择工况并执行多工况仿真，保存运行数据。
4. 在结果工作台中查看动态曲线和工程分析图。
5. 根据仿真 CSV 数据生成车辆三维运动动画。

## 技术组成

- **MATLAB：** 电机—整车耦合仿真及控制函数。
- **Python：** 桌面界面、仿真调度、批量运行和数据处理。
- **可视化：** 工程动态曲线及三维车辆运动视频。

## Windows 环境运行

运行环境要求：已安装 MATLAB，并配置与 MATLAB 版本匹配的 MATLAB Engine for Python；Python 环境支持 Tkinter；安装 `requirements.txt` 中列出的依赖。

安装依赖：

```powershell
python -m pip install -r requirements.txt
```

启动桌面程序：

```powershell
python app_v75_final.py
```

选择安装了 MATLAB Engine 的 Python 解释器，配置仿真参数并启动运行。

也可以通过命令行调用批量仿真程序：

```powershell
python sim_worker_v75_NissanLeaf2020_R1.py --limit 4
```

仿真结果保存在 `results/V75_Final/<timestamp>/`。

对已有仿真结果生成 3D 视频：

```powershell
python V75_Render3D_RealisticEV.py --scenario A --data-dir "results/V75_Final/<timestamp>"
```

## 源代码说明

| 文件 | 功能 |
|---|---|
| `ev_run_v75_NissanLeaf2020_R1.m` | MATLAB 电机—整车联合仿真主程序 |
| `v4_*.m` | 车辆、车速、电流控制及路径投影函数 |
| `V71_DefaultParams.m`、`V74_LoadConfig.m` | 默认参数及配置加载 |
| `app_v75_final.py` | 中英文双语桌面操作界面 |
| `sim_worker_v75_NissanLeaf2020_R1.py` | MATLAB Engine 调度及工况执行 |
| `result_dashboard.py` | 动态工程结果工作台 |
| `V75_Render3D_RealisticEV.py` | 车辆三维动画及视频生成 |
| `validate_results.py` | 仿真结果数值检查 |

## 当前模型配置

当前发布版本集成了基于 MATLAB 函数的 PMSM 电机模型、Frenet 反馈车辆控制器及 Nissan LEAF 参考车辆动力学模型，已接入的电机类型为 PMSM。项目重点展示电机、传动系统与整车动力学的联合仿真流程，以及基于 Python 的工程自动化能力。

本项目属于工程仿真软件演示。参考车型参数并非由整车厂标定的数字孪生模型，归档数据的数值检查也不能替代实车试验验证。
