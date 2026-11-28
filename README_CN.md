# 电动汽车电机—整车联合仿真平台

[English](README.md)

本项目基于MATLAB建立了永磁同步电机与电动汽车动力学的闭环联合仿真系统，以2020款Nissan LEAF为参考车型，实现了电机、传动系统、整车动力学及车辆控制器之间的耦合仿真。通过设置不同道路条件、车辆负载及电机故障工况，分析电机转矩、转速、电流、磁链和功率损耗的变化，以及这些变化对车辆速度、加速度、轮胎受力和路径跟踪性能的影响。同时，利用Python开发了可视化操作界面，实现仿真参数配置、MATLAB自动调用、多工况批量仿真、数据处理、动态曲线展示及三维车辆运动视频生成，提高了电机与整车联合仿真的自动化程度和工程分析效率。

## 运行方法

Windows环境下安装MATLAB及与版本匹配的MATLAB Engine for Python，确保Python支持Tkinter。

```powershell
python -m pip install -r requirements.txt
python app_v75_final.py
```

选择安装MATLAB Engine的Python解释器，配置参数并运行。命令行运行：

```powershell
python sim_worker_v75_NissanLeaf2020_R1.py --limit 4
```

结果保存至 `results/V75_Final/<timestamp>/`。四种默认工况为正常、坡道重载低附着、转矩故障与时滞、15%退磁。已有四工况数值检查均通过，见 [验证结果](examples/validation.json)。示例图位于 examples。

## 实现范围

当前为MATLAB函数联合仿真，未附带Simulink模型。实际控制器为Frenet反馈控制，已集成电机仅PMSM；外部控制器导入尚需适配才能运行。通用PMSM不是日产EM57标定模型，轴荷转移为准静态模型，SOC尚未形成有效电池约束。数值检查不等于实车验证；验证器使用默认质量和时间网格，自定义工况可能需要调整。自动文字报告不纳入发布版本。原始压缩包无MP4，可利用CSV重新生成视频。配置中的车型数据来源标注为NHTSA及日产2020新闻资料，未附原始资料。
