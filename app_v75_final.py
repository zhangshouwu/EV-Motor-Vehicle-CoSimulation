# -*- coding: utf-8 -*-
"""V75 Motor–Vehicle Co-Simulation Studio | bilingual configurable launcher.
The GUI edits only parameters explicitly supported by V74_LoadConfig.m.
The existing MATLAB plant/controller equations are preserved.
"""
import os, sys, json, queue, threading, subprocess, shutil, csv, math, traceback
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from pathlib import Path

APP_TITLE = "V75 | EV Motor–Vehicle Co-Simulation Studio"
DEFAULTS = {"Iz":2000,"Cf":45000,"Cr":42000,"Rw":0.32,"eta":0.95,
            "Tmin":-180,"tauMotor":0.15,"torqueCapacity":1,"faultTime":4,
            "grade":0,"Crr":0.012,"rho":1.225,"CdA":0.65,"delay_s":0}

# Keys accepted by V74_LoadConfig.m. Values are SI units.
VEHICLE_FIELDS = [
    ("m", "Vehicle mass / 整车质量", "kg"),
    ("Iz", "Yaw inertia / 横摆转动惯量", "kg·m²"),
    ("lf", "CG to front axle / 质心至前轴", "m"),
    ("lr", "CG to rear axle / 质心至后轴", "m"),
    ("Cf", "Front cornering stiffness / 前轮侧偏刚度", "N/rad"),
    ("Cr", "Rear cornering stiffness / 后轮侧偏刚度", "N/rad"),
    ("Rw", "Effective tire radius / 车轮有效半径", "m"),
    ("gear", "Final drive ratio / 主减速比", "-"),
    ("eta", "Drivetrain efficiency / 传动效率", "-"),
]
MOTOR_FIELDS = [
    ("Tmax", "Maximum torque limit / 最大转矩限值", "Nm"),
    ("Tmin", "Minimum torque limit / 最小转矩限值", "Nm"),
    ("tauMotor", "Motor response constant / 电机响应时间常数", "s"),
    ("torqueCapacity", "Available torque fraction / 可用转矩比例", "0–1"),
    ("faultTime", "Fault onset time / 故障发生时间", "s"),
]
ENV_FIELDS = [
    ("vInitial", "Initial speed / 初始车速", "m/s"),
    ("vTarget", "Target speed / 目标车速", "m/s"),
    ("mu", "Road friction coefficient / 路面附着系数", "-"),
    ("grade", "Road grade / 道路坡度", "rise/run"),
    ("Crr", "Rolling resistance coefficient / 滚阻系数", "-"),
    ("rho", "Air density / 空气密度", "kg/m³"),
    ("CdA", "Drag area / 风阻面积", "m²"),
    ("delay_s", "Control/actuation delay / 控制与执行时滞", "s"),
    ("socInitial", "Initial SOC (reserved) / 初始SOC（预留）", "0–1"),
]

class V75App:
    def __init__(self, root):
        self.root=root; self.root.title(APP_TITLE); self.root.geometry("1500x900"); self.root.minsize(1180,760)
        self.project_dir=Path(__file__).resolve().parent
        self.config_path=self.project_dir/"V75_NissanLeaf2020_Config.json"
        self.cfg=json.loads(self.config_path.read_text(encoding="utf-8"))
        self.q=queue.Queue(); self.proc=None; self.vars={}; self.road_var=tk.StringVar(value="DLC")
        self.motor_type=tk.StringVar(value="PMSM"); self.controller_var=tk.StringVar(value="SMC | Sliding Mode Control / 滑模控制")
        self.limit_var=tk.StringVar(value="4"); self.python_var=tk.StringVar(value=sys.executable)
        self.status=tk.StringVar(value="Ready | 就绪")
        self._build(); self._load_values(); self.root.after(120,self._poll)

    def _build(self):
        style=ttk.Style()
        try: style.theme_use("vista" if os.name=="nt" else "clam")
        except tk.TclError: pass

        # One-page engineering workspace: use the full width instead of four tabs.
        self.root.geometry("1500x900")
        self.root.minsize(1180,760)
        outer=ttk.Frame(self.root,padding=12)
        outer.pack(fill="both",expand=True)

        head=ttk.Frame(outer)
        head.pack(fill="x",pady=(0,8))
        ttk.Label(head,text="V75  EV MOTOR–VEHICLE CO-SIMULATION STUDIO",
                  font=("Segoe UI",18,"bold")).pack(anchor="w")
        ttk.Label(head,
                  text="电机—整车联合仿真工程平台  |  MATLAB/Simulink + Python  |  Customizable multilingual UI / 任意语言界面定制",
                  foreground="#42657a").pack(anchor="w",pady=(3,0))

        config=ttk.Frame(outer)
        config.pack(fill="both",expand=False)
        config.columnconfigure(0,weight=1,uniform="config")
        config.columnconfigure(1,weight=1,uniform="config")

        left=ttk.Frame(config)
        left.grid(row=0,column=0,sticky="nsew",padx=(0,6))
        right=ttk.Frame(config)
        right.grid(row=0,column=1,sticky="nsew",padx=(6,0))

        self._make_param_panel(left,"01 Vehicle Parameters / 车辆参数",VEHICLE_FIELDS)
        self._make_param_panel(left,"02 Motor Parameters / 电机参数",MOTOR_FIELDS)
        self._make_environment_panel(right)
        self._make_controller_panel(right)

        run=ttk.LabelFrame(outer,text="Simulation & Results / 联合仿真与结果",padding=9)
        run.pack(fill="x",pady=(9,7))
        row=ttk.Frame(run); row.pack(fill="x")
        ttk.Label(row,text="Scenarios / 工况数量").pack(side="left")
        ttk.Combobox(row,textvariable=self.limit_var,values=("1","2","3","4"),
                     width=5,state="readonly").pack(side="left",padx=6)
        ttk.Label(row,text="Python").pack(side="left",padx=(18,4))
        ttk.Entry(row,textvariable=self.python_var).pack(side="left",fill="x",expand=True)
        ttk.Button(row,text="Browse / 浏览",command=self._browse_python).pack(side="left",padx=5)

        actions=ttk.Frame(run); actions.pack(fill="x",pady=(8,0))
        self.run_btn=ttk.Button(actions,text="Run Co-Simulation / 开始联合仿真",
                                command=self._start)
        self.run_btn.pack(side="left")
        ttk.Button(actions,text="Open Results / 打开结果",
                   command=self._open_results).pack(side="left",padx=6)
        ttk.Button(actions,text="Save Configuration / 保存配置",
                   command=self._save_config).pack(side="left",padx=6)
        self.progress=ttk.Progressbar(run,mode="indeterminate")
        self.progress.pack(fill="x",pady=(8,0))

        logs=ttk.LabelFrame(outer,text="Execution Log / 运行日志",padding=7)
        logs.pack(fill="both",expand=True)
        self.log=tk.Text(logs,height=9,wrap="word",font=("Consolas",9))
        sb=ttk.Scrollbar(logs,command=self.log.yview)
        self.log.configure(yscrollcommand=sb.set)
        self.log.pack(side="left",fill="both",expand=True)
        sb.pack(side="right",fill="y")

        foot=ttk.Frame(outer); foot.pack(fill="x",pady=(5,0))
        ttk.Label(foot,textvariable=self.status).pack(side="left")
        ttk.Label(foot,
                  text="PMSM integrated | IM / BLDC / SRM: extension templates, not yet integrated",
                  foreground="#80612b").pack(side="right")

    def _make_param_panel(self,parent,title,fields):
        panel=ttk.LabelFrame(parent,text=title,padding=9)
        panel.pack(fill="both",expand=True,pady=(0,8))
        panel.columnconfigure(1,weight=1)
        panel.columnconfigure(2,weight=0)
        for i,(key,label,unit) in enumerate(fields):
            ttk.Label(panel,text=label).grid(row=i,column=0,sticky="w",pady=3,padx=(0,8))
            var=tk.StringVar(); self.vars[key]=var
            ttk.Entry(panel,textvariable=var,width=19).grid(row=i,column=1,sticky="ew",pady=3)
            ttk.Label(panel,text=unit,foreground="#777").grid(row=i,column=2,sticky="w",padx=(7,0))

    def _make_environment_panel(self,parent):
        panel=ttk.LabelFrame(parent,text="03 Road & Simulation Environment / 道路与仿真环境",padding=9)
        panel.pack(fill="both",expand=True,pady=(0,8))
        panel.columnconfigure(1,weight=1)
        ttk.Label(panel,text="Predefined road / 预制道路").grid(row=0,column=0,sticky="w",pady=4)
        roads=[("DLC | Double Lane Change / 双移线","DLC"),
               ("SLC | Single Lane Change / 单移线","SLC"),
               ("Urban Road / 城市道路","Urban"),
               ("Hill Road / 坡道路段","Hill")]
        ttk.Combobox(panel,textvariable=self.road_var,values=[x[1] for x in roads],
                     state="readonly",width=18).grid(row=0,column=1,sticky="w",padx=7)
        road_actions=ttk.Frame(panel); road_actions.grid(row=0,column=2,sticky="e")
        ttk.Button(road_actions,text="Generate / 生成",command=self._generate_road).pack(side="left",padx=2)
        ttk.Button(road_actions,text="Import CSV / 导入",command=self._import_road).pack(side="left",padx=2)
        self.road_status=ttk.Label(panel,text="Current road: V74_Road.csv / 当前道路：V74_Road.csv",
                                   foreground="#456")
        self.road_status.grid(row=1,column=0,columnspan=3,sticky="w",pady=(3,7))
        ttk.Separator(panel).grid(row=2,column=0,columnspan=3,sticky="ew",pady=5)
        for i,(key,label,unit) in enumerate(ENV_FIELDS):
            r=3+i
            ttk.Label(panel,text=label).grid(row=r,column=0,sticky="w",pady=2,padx=(0,8))
            var=tk.StringVar(); self.vars[key]=var
            ttk.Entry(panel,textvariable=var,width=19).grid(row=r,column=1,sticky="ew",pady=2)
            ttk.Label(panel,text=unit,foreground="#777").grid(row=r,column=2,sticky="w",padx=(7,0))

    def _make_controller_panel(self,parent):
        panel=ttk.LabelFrame(parent,text="04 Controller & Model Interface / 控制器与模型接口",padding=9)
        panel.pack(fill="both",expand=False,pady=(0,0))
        panel.columnconfigure(1,weight=1)
        ttk.Label(panel,text="Integrated controller / 当前控制器").grid(row=0,column=0,sticky="w",pady=4)
        ttk.Label(panel,text="SMC | Sliding Mode Control / 滑模控制（当前集成）",
                  foreground="#17623c").grid(row=0,column=1,sticky="w",padx=7)
        ttk.Label(panel,text="External controller / 外部控制器").grid(row=1,column=0,sticky="w",pady=4)
        self.ctrl_path=tk.StringVar(value="")
        ttk.Entry(panel,textvariable=self.ctrl_path).grid(row=1,column=1,sticky="ew",padx=7)
        ttk.Button(panel,text="Import .m / .slx",command=self._import_controller).grid(row=1,column=2)
        ttk.Label(panel,
                  text="Imported files are stored for adapter review; not executed until the I/O adapter is implemented and validated. / 外部文件目前仅导入保存，完成接口适配和验证前不会参与仿真。",
                  foreground="#8a5522",wraplength=650,justify="left").grid(row=2,column=0,columnspan=3,sticky="w",pady=(5,8))
        ttk.Separator(panel).grid(row=3,column=0,columnspan=3,sticky="ew",pady=4)
        ttk.Label(panel,text="Motor type / 电机类型").grid(row=4,column=0,sticky="w",pady=4)
        self.motor_type.set("PMSM | Integrated / 已集成")
        ttk.Combobox(panel,textvariable=self.motor_type,
                     values=("PMSM | Integrated / 已集成",
                             "IM | Adapter template / 接口模板",
                             "BLDC | Adapter template / 接口模板",
                             "SRM | Adapter template / 接口模板"),
                     state="readonly",width=39).grid(row=4,column=1,sticky="w",padx=7)
        ttk.Label(panel,
                  text="Only PMSM is connected to the current V75 plant. Other motor types are extension targets. / 当前V75动力学模型仅接入PMSM。",
                  foreground="#8a5522",wraplength=650,justify="left").grid(row=5,column=0,columnspan=3,sticky="w",pady=(4,0))

    def _make_param_tab(self,title,fields):
        tab=ttk.Frame(self.nb,padding=12); self.nb.add(tab,text=title)
        for i,(key,label,unit) in enumerate(fields):
            ttk.Label(tab,text=label).grid(row=i,column=0,sticky="w",pady=5)
            var=tk.StringVar(); self.vars[key]=var
            ttk.Entry(tab,textvariable=var,width=20).grid(row=i,column=1,sticky="w",padx=10)
            ttk.Label(tab,text=unit,foreground="#777").grid(row=i,column=2,sticky="w")
        tab.columnconfigure(3,weight=1)

    def _make_environment_tab(self):
        tab=ttk.Frame(self.nb,padding=12); self.nb.add(tab,text="03 Road & Environment / 道路与环境")
        ttk.Label(tab,text="Predefined road / 预制道路",font=("Segoe UI",10,"bold")).grid(row=0,column=0,sticky="w",pady=5)
        roads=[("DLC | Double Lane Change / 双移线","DLC"),("SLC | Single Lane Change / 单移线","SLC"),("Urban Road / 城市道路","Urban"),("Hill Road / 坡道路段","Hill")]
        ttk.Combobox(tab,textvariable=self.road_var,values=[x[1] for x in roads],state="readonly",width=18).grid(row=0,column=1,sticky="w",padx=8)
        ttk.Button(tab,text="Generate road template / 生成道路模板",command=self._generate_road).grid(row=0,column=2,padx=5)
        ttk.Button(tab,text="Import CSV / 导入道路",command=self._import_road).grid(row=0,column=3,padx=5)
        self.road_status=ttk.Label(tab,text="Current road: V74_Road.csv / 当前道路：V74_Road.csv",foreground="#456")
        self.road_status.grid(row=1,column=0,columnspan=4,sticky="w",pady=8)
        ttk.Separator(tab).grid(row=2,column=0,columnspan=4,sticky="ew",pady=8)
        for i,(key,label,unit) in enumerate(ENV_FIELDS):
            ttk.Label(tab,text=label).grid(row=3+i,column=0,sticky="w",pady=3)
            var=tk.StringVar(); self.vars[key]=var
            ttk.Entry(tab,textvariable=var,width=18).grid(row=3+i,column=1,sticky="w",padx=8)
            ttk.Label(tab,text=unit,foreground="#777").grid(row=3+i,column=2,sticky="w")
        tab.columnconfigure(4,weight=1)

    def _make_controller_tab(self):
        tab=ttk.Frame(self.nb,padding=12); self.nb.add(tab,text="04 Controller / 控制器")
        ttk.Label(tab,text="Integrated controller / 当前集成控制器").grid(row=0,column=0,sticky="w",pady=6)
        ttk.Label(tab,textvariable=self.controller_var,foreground="#17623c").grid(row=0,column=1,sticky="w",padx=8)
        ttk.Label(tab,text="Controller source / 外部控制器文件").grid(row=1,column=0,sticky="w",pady=6)
        self.ctrl_path=tk.StringVar(value="")
        ttk.Entry(tab,textvariable=self.ctrl_path,width=58).grid(row=1,column=1,sticky="ew",padx=8)
        ttk.Button(tab,text="Import .m / .slx",command=self._import_controller).grid(row=1,column=2)
        ttk.Label(tab,text="Imported controllers are stored for interface review; they are NOT executed until an adapter is implemented and validated.\n导入文件目前仅保存并供接口检查；完成适配器和验证前，不会冒充已接入运行。",foreground="#8a5522",wraplength=850).grid(row=2,column=0,columnspan=3,sticky="w",pady=12)
        ttk.Label(tab,text="Motor type / 电机类型").grid(row=3,column=0,sticky="w",pady=6)
        self.motor_type.set("PMSM")
        ttk.Combobox(tab,textvariable=self.motor_type,values=("PMSM | Integrated / 已集成","IM | Adapter template / 接口模板","BLDC | Adapter template / 接口模板","SRM | Adapter template / 接口模板"),state="readonly",width=42).grid(row=3,column=1,sticky="w",padx=8)
        ttk.Label(tab,text="Only PMSM is currently connected to the V75 plant. Other types are extension targets.\n当前V75动力学模型仅接入PMSM；其他类型为扩展接口目标。",foreground="#8a5522").grid(row=4,column=0,columnspan=3,sticky="w",pady=8)
        tab.columnconfigure(1,weight=1)

    def _load_values(self):
        p=self.cfg.get("parameters",{})
        for k,v in self.vars.items():
            if k in p: v.set(str(p[k]))
            elif k in DEFAULTS: v.set(str(DEFAULTS[k]))
        road=self.cfg.get("scenarios",[{}])[0].get("road_csv","V74_Road.csv")
        self.road_status.configure(text=f"Current road: {road} / 当前道路：{road}")

    def _num(self,key):
        try: return float(self.vars[key].get())
        except Exception: raise ValueError(f"Invalid numeric value for {key}: {self.vars[key].get()}")

    def _save_config(self,quiet=False):
        try:
            for key in self.vars:
                if key in {k for k,_,_ in VEHICLE_FIELDS+MOTOR_FIELDS+ENV_FIELDS}:
                    val=self._num(key)
                    if not math.isfinite(val): raise ValueError(f"{key} must be finite")
            params=self.cfg.setdefault("parameters",{})
            for key in self.vars: params[key]=self._num(key)
            # Keep the existing scenario-specific stress/fault overrides intentional.
            self.config_path.write_text(json.dumps(self.cfg,ensure_ascii=False,indent=2),encoding="utf-8")
            if not quiet: messagebox.showinfo("V75","Configuration saved / 配置已保存")
            return True
        except Exception as e:
            messagebox.showerror("Configuration error / 配置错误",str(e)); return False

    def _generate_road(self):
        kind=self.road_var.get(); x=[i*2.0 for i in range(601)]; y=[]; mu=[]; grade=[]
        for xx in x:
            if kind=="DLC":
                # Smooth double lane change: two half-cosine lateral transitions.
                def step(z,a,b,h): return 0 if z<a else (h if z>b else h*(1-math.cos(math.pi*(z-a)/(b-a)))/2)
                yy=step(xx,35,55,3.5)-step(xx,85,105,3.5)
                gg=0.0; mm=self._safe_param("mu",0.85)
            elif kind=="SLC":
                yy=0 if xx<40 else (3.5 if xx>65 else 1.75*(1-math.cos(math.pi*(xx-40)/25)))
                gg=0.0; mm=self._safe_param("mu",0.85)
            elif kind=="Urban":
                yy=0.8*math.sin(xx/22)+0.25*math.sin(xx/7); gg=0.0; mm=self._safe_param("mu",0.85)
            else:
                yy=0.0; gg=0.06 if 30<=xx<=850 else 0.0; mm=self._safe_param("mu",0.85)
            y.append(yy); mu.append(mm); grade.append(gg*100)
        name={"DLC":"Road_DLC.csv","SLC":"Road_SLC.csv","Urban":"Road_Urban.csv","Hill":"Road_Hill_6pct.csv"}[kind]
        path=self.project_dir/name
        with path.open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f); w.writerow(["x_m","y_m","mu","grade_percent"]); w.writerows(zip(x,y,mu,grade))
        self._set_road_for_all(name); self._append(f"Generated {name} ({len(x)} points).")

    def _safe_param(self,key,default):
        try:return self._num(key)
        except:return default

    def _import_road(self):
        f=filedialog.askopenfilename(filetypes=[("Road CSV","*.csv"),("All files","*.*")])
        if not f:return
        try:
            with open(f,newline="",encoding="utf-8-sig") as h:
                r=csv.DictReader(h); names=r.fieldnames or []
                if not {"x_m","y_m"}.issubset(names): raise ValueError("Road CSV must include x_m and y_m columns / 必须包含x_m、y_m列")
                rows=list(r)
                if len(rows)<2 or len(rows)>1500: raise ValueError("Road requires 2–1500 rows / 道路数据须为2–1500行")
                xx=[float(z["x_m"]) for z in rows]
                if any(not math.isfinite(v) for v in xx) or any(b<=a for a,b in zip(xx,xx[1:])): raise ValueError("x_m must be finite and strictly increasing / x_m必须有限且严格递增")
            dest=self.project_dir/Path(f).name
            if Path(f).resolve()!=dest.resolve(): shutil.copy2(f,dest)
            self._set_road_for_all(dest.name); self._append(f"Imported road: {dest.name}")
        except Exception as e: messagebox.showerror("Road import error / 道路导入错误",str(e))

    def _set_road_for_all(self,name):
        for sc in self.cfg.get("scenarios",[]): sc["road_csv"]=name
        self.road_status.configure(text=f"Current road: {name} / 当前道路：{name}")
        self._save_config(quiet=True)

    def _import_controller(self):
        f=filedialog.askopenfilename(filetypes=[("MATLAB / Simulink","*.m *.slx"),("MATLAB function","*.m"),("Simulink model","*.slx")])
        if f:
            dest=self.project_dir/"user_controllers"; dest.mkdir(exist_ok=True); target=dest/Path(f).name
            shutil.copy2(f,target); self.ctrl_path.set(str(target)); self._append(f"Controller imported for adapter review: {target}")
            messagebox.showinfo("Controller imported / 控制器已导入","File stored. It is not active until its I/O adapter is implemented and validated.\n文件已保存；完成输入输出适配和验证前不会参与仿真。")

    def _browse_python(self):
        f=filedialog.askopenfilename(filetypes=[("Python","python.exe"),("All files","*.*")])
        if f:self.python_var.set(f)

    def _start(self):
        if self.proc and self.proc.poll() is None:return messagebox.showinfo("V75","Simulation already running / 仿真正在运行")
        if not self._save_config(quiet=True):return
        py=Path(self.python_var.get().strip()); worker=self.project_dir/"sim_worker_v75_NissanLeaf2020_R1.py"
        if not py.is_file():return messagebox.showerror("Python","Select valid Python executable / 请选择有效Python解释器")
        if not worker.is_file():return messagebox.showerror("Worker",f"Missing worker: {worker}")
        self.log.delete("1.0","end"); self._append("Starting V75 Motor–Vehicle Co-Simulation… / 正在启动电机—整车联合仿真…")
        self.status.set("Running / 运行中"); self.run_btn.configure(state="disabled"); self.progress.start(12)
        cmd=[str(py),str(worker),"--limit",self.limit_var.get()]
        threading.Thread(target=self._run_process,args=(cmd,),daemon=True).start()

    def _run_process(self,cmd):
        try:
            self.proc=subprocess.Popen(cmd,cwd=self.project_dir,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding="utf-8",errors="replace",bufsize=1)
            for line in self.proc.stdout:self.q.put(line.rstrip())
            self.q.put(f"PROCESS_EXIT_CODE={self.proc.wait()}")
        except Exception as e:self.q.put(f"ERROR: {e}"); self.q.put("PROCESS_EXIT_CODE=-1")

    def _append(self,s):self.log.insert("end",s+"\n");self.log.see("end")
    def _poll(self):
        try:
            while True:
                line=self.q.get_nowait(); self._append(line)
                if line.startswith("PROCESS_EXIT_CODE="):
                    code=int(line.split("=",1)[1]); self.progress.stop(); self.run_btn.configure(state="normal")
                    self.status.set("Completed / 完成" if code==0 else f"Failed ({code}) / 失败")
                    if code==0:
                        self.status.set("Completed / 完成 — opening engineering dashboard / 正在打开工程结果界面")
                        try:
                            from result_dashboard import open_results_dashboard
                            result_dir = self._latest_validated_result()
                            if result_dir is None:
                                raise FileNotFoundError("No validated result folder containing validation.json and scenario CSV files was found.")
                            open_results_dashboard(self.root, result_dir, self.cfg)
                            self._append(f"Engineering dashboard opened: {result_dir}")
                        except Exception as e:
                            detail = traceback.format_exc()
                            self._append(f"Dashboard launch error: {e}")
                            self._append(detail)
                            try:
                                errfile = self.project_dir/"results"/"V75_Final"/"dashboard_error.log"
                                errfile.parent.mkdir(parents=True, exist_ok=True)
                                errfile.write_text(detail, encoding="utf-8")
                            except Exception:
                                pass
                            messagebox.showerror("Results Dashboard / 结果界面",
                                f"Simulation completed, but the dashboard could not open.\\n{type(e).__name__}: {e}\\nFull details: results\\V75_Final\\dashboard_error.log")
                    else:
                        messagebox.showerror("V75","Run failed; inspect log / 运行失败，请检查日志")
        except queue.Empty:pass
        self.root.after(120,self._poll)

    def _latest_validated_result(self):
        root = self.project_dir/"results"/"V75_Final"
        if not root.exists():
            return None
        expected = (
            "V75_NissanLeaf2020_A_Normal.csv",
            "V75_NissanLeaf2020_B_Hill_Load_LowGrip.csv",
            "V75_NissanLeaf2020_C_TorqueFault_Delay.csv",
            "V75_NissanLeaf2020_D_Demag15.csv",
            "V75_NissanLeaf2020_Normal.csv",
            "V75_NissanLeaf2020_Hill_Load_LowGrip.csv",
            "V75_NissanLeaf2020_TorqueFault_Delay.csv",
            "V75_NissanLeaf2020_Demag15.csv",
        )
        candidates = []
        for folder in root.iterdir():
            if folder.is_dir() and (folder/"validation.json").is_file():
                if any((folder/name).is_file() for name in expected):
                    candidates.append(folder)
        return max(candidates, key=lambda p: p.stat().st_mtime) if candidates else None

    def _open_results(self):
        folder=self.project_dir/"results"/"V75_Final"; folder.mkdir(parents=True,exist_ok=True)
        if os.name=="nt":os.startfile(folder)
        else:messagebox.showinfo("Results",str(folder))

if __name__=="__main__":
    root=tk.Tk(); V75App(root); root.mainloop()
