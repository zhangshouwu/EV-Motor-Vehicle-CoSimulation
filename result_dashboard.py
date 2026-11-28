from pathlib import Path
import tkinter as tk
from tkinter import ttk
import time, os, sys, subprocess, threading
import numpy as np
import pandas as pd
from matplotlib import rcParams, font_manager
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
for name in ['Microsoft YaHei','SimHei','Noto Sans CJK SC','WenQuanYi Zen Hei']:
    if any(f.name==name for f in font_manager.fontManager.ttflist):
        rcParams['font.family']=[name,'DejaVu Sans']; break
rcParams['axes.unicode_minus']=False
FILES={
 'A': ('V75_NissanLeaf2020_A_Normal.csv','V75_NissanLeaf2020_Normal.csv'),
 'B': ('V75_NissanLeaf2020_B_Hill_Load_LowGrip.csv','V75_NissanLeaf2020_Hill_Load_LowGrip.csv'),
 'C': ('V75_NissanLeaf2020_C_TorqueFault_Delay.csv','V75_NissanLeaf2020_TorqueFault_Delay.csv'),
 'D': ('V75_NissanLeaf2020_D_Demag15.csv','V75_NissanLeaf2020_Demag15.csv')
}
LABELS={'A':'Normal / 正常','B':'Hill + low grip / 坡道低附着','C':'Torque fault + delay / 转矩故障与时滞','D':'Demagnetization / 退磁'}
PAGES=[('Vehicle / 整车',[('Lateral error / 横向误差','m',['lateralError_m']),('Vehicle speed / 车速','m/s',['vx_mps']),('Longitudinal acceleration / 纵向加速度','m/s²',['axLong_mps2']),('Front grip utilization / 前轴附着利用率','1',['frontGripUtil']),('Steering / 转向','rad',['steer_rad'])]),('Motor fault analysis / 电机故障分析',[('Torque response / 转矩响应','Nm',['torqueCmd_Nm','torqueLimited_Nm','motorTorque_Nm']),('Torque capacity & flux ratio / 转矩能力与磁链比例','1',['torqueCapacity','demagRatio']),('dq current / 电流','A',['id_A','iq_A']),('Power / 功率','kW',['electricalPower_W','mechanicalPower_W']),('PM flux / 永磁磁链','Wb',['psiF_Wb']),('Front axle force / 前轴驱动力','N',['frontFxActual_N'])]),('Coupling / 耦合',[('Motor torque / 电机转矩','Nm',['motorTorque_Nm']),('Front force / 前轴驱动力','N',['frontFxActual_N','frontLongGripCapacity_N']),('Axle load / 轴荷','N',['FzfDynamic_N','FzrDynamic_N']),('Acceleration / 加速度','m/s²',['axLong_mps2']),('Grade resistance / 坡度阻力','N',['gradeResistance_N']),('Demagnetization factor / 磁链比例','1',['demagRatio'])])]
SIGNALS={'torqueCmd_Nm':'Command / 指令','torqueLimited_Nm':'Limited / 限幅','motorTorque_Nm':'Actual / 实际','torqueCapacity':'Capacity / 转矩能力','demagRatio':'Flux ratio / 磁链比例','id_A':'Id / d轴','iq_A':'Iq / q轴','electricalPower_W':'Electrical / 电功率','mechanicalPower_W':'Mechanical / 机械功率','psiF_Wb':'PM flux / 永磁磁链','frontFxActual_N':'Front force / 前轴力'}
class Dashboard:
 def __init__(self,master,folder,cfg=None):
    self.master=master; self.folder=Path(folder); self.data={}
    for key,names in FILES.items():
        source=next((self.folder/name for name in names if (self.folder/name).is_file()),None)
        if source is not None:
            frame=pd.read_csv(source)
            required={'time_s','x_m','y_m','yaw_rad'}
            missing=required-set(frame.columns)
            if missing: raise ValueError(f'{source.name} missing columns: {sorted(missing)}')
            if len(frame)<2: raise ValueError(f'{source.name} has fewer than two samples')
            self.data[key]=frame
    if not self.data: raise FileNotFoundError(f'No V75 scenario CSVs found in {self.folder}')
    self.windows={}; self.playing=False; self.pos=0.; self.last=time.monotonic(); self.updating=False
    self.root=tk.Toplevel(master); self.root.title('V75 Results / 仿真结果'); self.root.geometry(f'{min(1150,self.root.winfo_screenwidth()-60)}x240'); self.root.protocol('WM_DELETE_WINDOW',self.close)
    self.sc=tk.StringVar(value=next(iter(self.data))); self.rate=tk.StringVar(value='1'); self.clock=tk.StringVar(); bar=ttk.Frame(self.root,padding=10); bar.pack(fill='both',expand=True)
    cb=ttk.Combobox(bar,textvariable=self.sc,values=list(self.data),state='readonly',width=5); cb.pack(side='top',anchor='w'); cb.bind('<<ComboboxSelected>>',lambda e:self.reset())
    row=ttk.Frame(bar); row.pack(fill='x');
    for label,fn in [('Play / 播放',self.play),('Pause / 暂停',self.pause),('Restart / 重播',self.restart)]: ttk.Button(row,text=label,command=fn).pack(side='left')
    ttk.Combobox(row,textvariable=self.rate,values=['0.5','1','2','4'],state='readonly',width=5).pack(side='left'); ttk.Label(row,textvariable=self.clock).pack(side='left',padx=8)
    self.slider=ttk.Scale(bar,from_=0,to=self.end(),command=self.seek); self.slider.pack(fill='x',pady=8)
    row=ttk.Frame(bar); row.pack(fill='x');
    for i,(label,_) in enumerate(PAGES): ttk.Button(row,text=label,command=lambda i=i:self.open(i)).pack(side='left')
    ttk.Button(row,text='Compare / 对比',command=lambda:self.open(3)).pack(side='left')
    ttk.Button(row,text='Open all / 全部窗口',command=self.open_all).pack(side='left',padx=5)
    ttk.Button(row,text='Render 3D MP4 / 生成高精度3D视频',command=self.render_realistic_video).pack(side='left',padx=5)
    self.open(0); self.open(1); self.tick()
 def open_all(self):
    for i in range(4): self.open(i)
 def render_realistic_video(self):
    renderer=Path(__file__).resolve().parent/'V75_Render3D_RealisticEV.py'
    if not renderer.is_file():
        from tkinter import messagebox
        messagebox.showerror('3D renderer / 三维渲染','V75_Render3D_RealisticEV.py not found in project folder. / 项目目录中未找到3D渲染程序')
        return
    code=self.sc.get()
    out=self.folder/'3D_Video'
    out.mkdir(exist_ok=True)
    project=Path(__file__).resolve().parent
    command=[sys.executable,str(renderer),'--scenario',code,'--fps','20','--duration','0','--quality','high','--camera','follow','--project',str(project),'--data-dir',str(self.folder),'--outdir',str(out)]
    def worker():
        try:
            proc=subprocess.run(command,capture_output=True,text=True,encoding='utf-8',errors='replace')
            self.root.after(0,lambda:self._render_done(proc.returncode,proc.stdout,proc.stderr,out))
        except Exception as exc:
            self.root.after(0,lambda msg=str(exc):self._render_done(-1,'',msg,out))
    threading.Thread(target=worker,daemon=True).start()
 def _render_done(self,code,stdout,stderr,out):
    from tkinter import messagebox
    if code==0:
        messagebox.showinfo('3D video / 三维视频','Rendering completed / 渲染完成\\n'+str(out))
    else:
        detail=(stderr or stdout)[-2500:]
        messagebox.showerror('3D video / 三维视频','Rendering failed / 渲染失败\\n'+detail)
 def d(self): return self.data[self.sc.get()]
 def end(self): return float(self.d().time_s.iloc[-1])
 def play(self):
    if self.pos>=self.end(): self.pos=0
    self.last=time.monotonic(); self.playing=True
 def pause(self): self.playing=False
 def restart(self): self.pos=0; self.play()
 def seek(self,v):
    if not self.updating: self.pos=float(v); self.draw()
 def reset(self):
    self.pause(); self.pos=0; self.slider.configure(to=self.end());
    for i in list(self.windows): self.build(i)
    self.draw()
 def close(self):
    for w,*_ in self.windows.values(): w.destroy()
    self.root.destroy()
 def open(self,i):
    if i in self.windows: self.windows[i][0].deiconify(); self.windows[i][0].lift(); return
    w=tk.Toplevel(self.root); w.title(PAGES[i][0] if i<3 else 'Comparison / 工况对比'); sw=w.winfo_screenwidth(); sh=w.winfo_screenheight(); w.geometry(f'{min(1250,int(sw*.85))}x{min(780,int(sh*.75))}'); w.minsize(650,400); w.protocol('WM_DELETE_WINDOW',lambda:self.remove(i)); f=Figure(figsize=(10,6),layout='constrained'); c=FigureCanvasTkAgg(f,master=w); c.get_tk_widget().pack(fill='both',expand=True); self.windows[i]=(w,f,c,[],None); self.build(i); self.draw()
 def remove(self,i): self.windows.pop(i)[0].destroy()
 def build(self,i):
    w,f,c,_,_=self.windows[i]; f.clear(); lines=[]; scene=None; d=self.d(); t=d.time_s.to_numpy(); idx=np.unique(np.r_[np.arange(0,len(d),max(1,len(d)//1600)),len(d)-1]);
    if i==3:
        for j,(col,title,unit) in enumerate([('motorTorque_Nm','Torque / 转矩','Nm'),('vx_mps','Speed / 车速','m/s'),('psiF_Wb','Flux / 磁链','Wb'),('lateralError_m','Error / 横向误差','m')]):
            ax=f.add_subplot(2,2,j+1); ax.set(title=title,ylabel=unit,xlabel='Time / 时间 (s)'); ax.grid(alpha=.25)
            for k,a in self.data.items():
                if col in a: ax.plot(a.time_s,a[col],label=k,lw=1)
            ax.legend(); lines.append((ax.axvline(0,color='black',lw=.8),None,None))
    else:
        if i==0:
            ax=f.add_subplot(2,3,1,projection='3d'); ax.set_title('3D replay / 三维回放'); ax.set_box_aspect((2.5,1,0.5)); ax.view_init(28,-65); scene=ax
        for j,(title,unit,cols) in enumerate(PAGES[i][1],start=2 if i==0 else 1):
            ax=f.add_subplot(2,3,j); ax.set(title=title,ylabel=unit,xlabel='Time / 时间 (s)'); ax.grid(alpha=.25); ax.set_xlim(0,self.end());
            for col in cols:
                if col not in d: continue
                y=d[col].to_numpy()/(1000 if unit=='kW' else 1); ax.plot(t[idx],y[idx],alpha=.17,lw=1); line,=ax.plot([],[],label=SIGNALS.get(col,col),lw=1.4); lines.append((line,t[idx],y[idx]))
            if len(cols)>1: ax.legend(fontsize=7)
    if i==1:
        active=np.zeros(len(d),dtype=bool)
        for key in ('torqueCapacity','demagRatio'):
            if key in d: active |= d[key].to_numpy()<.999
        if active.any():
            onset=t[np.flatnonzero(active)[0]]
            for ax in f.axes: ax.axvline(onset,color='#d62728',ls='--',lw=1)
        f.suptitle(LABELS[self.sc.get()]+' | Motor fault analysis / 电机故障分析',fontsize=13)
    self.windows[i]=(w,f,c,lines,scene)
 def draw(self):
    d=self.d(); n=min(len(d)-1,np.searchsorted(d.time_s,self.pos)); r=d.iloc[n]; self.clock.set(f'{LABELS[self.sc.get()]} | {self.pos:.2f} / {self.end():.2f} s'); self.updating=True; self.slider.set(self.pos); self.updating=False
    for page,(w,f,c,lines,ax) in list(self.windows.items()):
        if page==1:
            cap=r.get('torqueCapacity',np.nan); flux=r.get('demagRatio',np.nan)
            status='Torque loss / 转矩损失' if cap<.999 else 'Demagnetization / 退磁' if flux<.999 else 'No active fault / 无活动故障' if np.isfinite(cap) and np.isfinite(flux) else 'Unknown / 未知'
            f.suptitle(f'{status} | {self.pos:.2f} s | T={r.get("motorTorque_Nm",np.nan):.1f} Nm | {r.get("motorRPM",np.nan):.0f} rpm',fontsize=13)
        for line,t,y in lines:
            if t is None: line.set_xdata([self.pos,self.pos])
            else:
                k=np.searchsorted(t,self.pos,side='right'); line.set_data(t[:k],y[:k])
        if ax is not None:
            ax.clear(); x=float(r.x_m); y=float(r.y_m); yaw=float(r.yaw_rad); mask=(d.x_m>=x-20)&(d.x_m<=x+65); xx=d.x_m[mask].to_numpy()[::max(1,int(mask.sum())//250)]; yy=d.roadY_m[mask].to_numpy()[::max(1,int(mask.sum())//250)];
            if len(xx)>1:
                ax.plot(xx,yy,np.zeros_like(xx),'--',color='gray'); ax.plot(xx,yy+1.8,np.zeros_like(xx),color='gray'); ax.plot(xx,yy-1.8,np.zeros_like(xx),color='gray')
            p=np.array([[-2,-.9],[2,-.9],[2,.9],[-2,.9]])@np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]])+[x,y]; b=np.c_[p,np.full(4,.3)]; top=np.c_[p,np.full(4,1.4)]; faces=[top,b]+[[b[j],b[(j+1)%4],top[(j+1)%4],top[j]] for j in range(4)]; ax.add_collection3d(Poly3DCollection(faces,facecolor='#3678a8',edgecolor='#18384c',alpha=.95)); ax.set(xlim=(x-20,x+65),ylim=(y-12,y+12),zlim=(0,5),title='3D schematic / 三维示意'); ax.set_box_aspect((3,1,.35)); ax.view_init(32,-65)
        c.draw_idle()
 def tick(self):
    if not self.root.winfo_exists(): return
    now=time.monotonic()
    if self.playing:
        self.pos=min(self.end(),self.pos+(now-self.last)*float(self.rate.get())); self.draw(); self.playing=self.pos<self.end()
    self.last=now; self.root.after(100,self.tick)
def open_results_dashboard(master,result_dir,cfg=None): return Dashboard(master,result_dir,cfg)
