"""V7.6 perspective EV cutaway | Real V75 CSV -> transparent single-motor FWD 3D MP4.

Requires: numpy, pyvista, vtk, imageio-ffmpeg.
Run: python V73_Render3D.py --scenario A --duration 5
     python V73_Render3D.py --scenario A --camera fixed --duration 12
     python V73_Render3D.py --scenario all
No Simulink model or existing CSV is modified.
"""
from __future__ import annotations
import argparse
import csv
import math
from pathlib import Path
import numpy as np

NAMES = {'A': 'A_Normal', 'B': 'B_Hill_Load_LowGrip', 'C': 'C_TorqueFault_Delay', 'D': 'D_Demag15'}
COLORS = {'A': '#2d77c7', 'B': '#e66b32', 'C': '#e4ac27', 'D': '#9b72cf'}
WHEEL_RADIUS = 0.34  # visualization wheel radius, meters


def load_csv(path):
    with path.open(newline='', encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        raise ValueError(f'Not enough samples: {path}')
    required = ('time_s', 'x_m', 'y_m', 'yaw_rad', 'vx_mps', 'motorTorque_Nm', 'lateralError_m')
    missing = [key for key in required if key not in rows[0]]
    if missing:
        raise ValueError(f'{path.name} missing columns: {missing}')
    optional = ('vy_mps', 'steerAngle_rad', 'delta_rad', 'steering_rad', 'frontGripUtil',
                'motorTorqueCmd_Nm', 'torqueCmd_Nm', 'torqueCapacity_Nm', 'torqueCap_Nm',
                'lambda', 'x_pm_flux_linkage', 'fluxLinkage_Wb', 'motorFlux_Wb',
                'slipRatioFront', 'frontSlipRatio', 'steer_rad', 'roadY_m', 'torqueCapacity', 'demagRatio', 'psiF_Wb', 'motorRPM', 'id_A', 'iq_A', 'frontFx_N')
    keys = list(required) + [key for key in optional if key in rows[0]]
    data = {key: np.array([float(row[key]) for row in rows], dtype=float) for key in keys}
    if not np.all(np.diff(data['time_s']) > 0):
        raise ValueError('Time must increase strictly')
    if not all(np.all(np.isfinite(a)) for a in data.values()):
        raise ValueError('CSV contains non-finite data')
    return data


def road_y(x):
    s = np.clip((np.asarray(x) - 180.0) / 200.0, 0.0, 1.0)
    return 3.5 * (10*s**3 - 15*s**4 + 6*s**5)


def add_road(plotter):
    import pyvista as pv
    xx = np.arange(-25., 675., 1.5)
    yy = road_y(xx)
    terrain = pv.Plane(center=(325, 0, -0.15), direction=(0, 0, 1), i_size=780, j_size=120)
    plotter.add_mesh(terrain, color='#527647', ambient=0.4)
    n = len(xx)
    pts = np.vstack((np.column_stack((xx, yy - 5.5, np.zeros(n))),
                     np.column_stack((xx, yy + 5.5, np.zeros(n)))))
    faces = []
    for i in range(n - 1):
        faces.extend((4, i, i+1, n+i+1, n+i))
    plotter.add_mesh(pv.PolyData(pts, np.asarray(faces)), color='#343a40', roughness=0.9)
    for offset, color, width in ((0, '#48a9ff', 5), (-2.0, 'white', 3), (2.0, 'white', 3)):
        pts_line = np.column_stack((xx, yy + offset, np.full(n, 0.045)))
        plotter.add_mesh(pv.lines_from_points(pts_line), color=color, line_width=width)
    # Fixed transverse road markings provide optical flow, independent of camera.
    for x in np.arange(-15., 670., 5.):
        yc=float(road_y(x))
        for side in (-1,1):
            plotter.add_mesh(pv.Box(bounds=(x,x+1.6,yc+side*4.6-.07,yc+side*4.6+.07,.02,.035)),color='white')
    # Stationary, regularly spaced visual references. They do not encode measured road assets.
    for x in np.arange(10., 651., 30.):
        yc = float(road_y(x))
        for side in (-1, 1):
            y = yc + side * 10.5
            trunk = pv.Cylinder(center=(x, y, 1.35), direction=(0, 0, 1),
                                radius=0.16, height=2.7, resolution=10)
            crown = pv.Cone(center=(x, y, 3.7), direction=(0, 0, 1),
                            radius=1.1, height=3.5, resolution=10)
            plotter.add_mesh(trunk, color='#73513c', smooth_shading=False)
            plotter.add_mesh(crown, color='#286044', smooth_shading=False)
    # Short shoulder posts help communicate speed even with a tracking camera.
    for x in np.arange(0., 651., 15.):
        yc = float(road_y(x))
        for side in (-1, 1):
            plotter.add_mesh(pv.Box(bounds=(x-0.08, x+0.08,
                                            yc+side*5.1-0.08, yc+side*5.1+0.08,
                                            0.05, 0.85)), color='#eeeeea')


def build_vehicle(plotter):
    """Detailed stylized EV hatchback with visible front e-drive cutaway."""
    import pyvista as pv
    rigid, wheels = [], []

    def add(mesh, color, opacity=1.0, metallic=0.0, roughness=0.45):
        actor = plotter.add_mesh(mesh, color=color, opacity=opacity,
                                 smooth_shading=True, metallic=metallic,
                                 roughness=roughness)
        rigid.append(actor)
        return actor

    # Lofted hatchback shell: cross sections in longitudinal direction.
    def loft(sections):
        pts=[]; n=48
        for x,w,lo,hi in sections:
            for t in np.linspace(0,2*np.pi,n,endpoint=False):
                c,q=np.cos(t),np.sin(t)
                pts.append((x,w*np.sign(c)*abs(c)**0.55,(lo+hi)/2+(hi-lo)/2*np.sign(q)*abs(q)**0.65))
        faces=[]
        for i in range(len(sections)-1):
            for j in range(n):
                k=(j+1)%n; faces.extend([4,i*n+j,i*n+k,(i+1)*n+k,(i+1)*n+j])
        faces.extend([n,*range(n-1,-1,-1),n,*range((len(sections)-1)*n,len(sections)*n)])
        return pv.PolyData(np.array(pts),np.array(faces)).triangulate().compute_normals(auto_orient_normals=True)
    paint='#b4c5d4'
    # Rear hatch, passenger body and nose; translucent front hood only.
    add(loft([(-2.22,.62,.52,.91),(-2.12,.82,.44,1.02),(-1.85,.89,.43,1.06),(-1.35,.88,.43,1.08),(-.6,.86,.43,1.09),(.25,.86,.43,1.08),(.72,.86,.43,1.04)]),paint,1, .45,.28)
    hood = add(loft([(.72,.86,.43,1.04),(1.1,.88,.43,1.00),(1.55,.87,.43,.94),(1.95,.80,.46,.85),(2.18,.66,.52,.76),(2.24,.52,.57,.70)]),paint,1,.35,.3)
    add(loft([(-1.83,.65,.99,1.08),(-1.48,.73,1.00,1.36),(-1.05,.72,1.02,1.51),(-.55,.71,1.03,1.57),(.05,.70,1.03,1.55),(.42,.69,1.02,1.43),(.82,.72,1.01,1.08)]),'#263e50',.88,.25,.2)
    add(loft([(-1.18,.66,1.43,1.49),(-.95,.67,1.48,1.54),(-.5,.67,1.51,1.58),(.02,.65,1.49,1.55),(.25,.60,1.45,1.50)]),paint,1,.45,.25)
    for side in (-1,1):
        for xx in (-.85,.05):
            add(pv.Box(bounds=(xx-.015,xx+.015,side*.73-.025,side*.73+.025,1.07,1.43)), '#202b35')
        add(pv.Sphere(center=(.55,side*.91,1.13),radius=1).scale((.17,.12,.075)),paint,1,.4)
        add(pv.Sphere(center=(-2.13,side*.68,.94),radius=1).scale((.10,.17,.09)),'#d92c37')
        add(pv.Sphere(center=(2.04,side*.65,.82),radius=1).scale((.19,.15,.055)),'#e6f5ff')
        for xx in (-.95,.02):
            add(pv.Sphere(center=(xx,side*.865,1.01),radius=1).scale((.10,.025,.025)),'#b8c7d2')
    add(pv.Box(bounds=(-2.22,-2.15,-.30,.30,.65,.78)),'#d8dce0')

    # Sculpted wheel arch lips, rocker trim and rear bumper details.
    for side in (-1,1):
        for xx in (-1.56357,1.13665):
            angles=np.linspace(0,np.pi,48)
            arch=np.column_stack((xx+.39*np.cos(angles),np.full_like(angles,side*.89),.34+.39*np.sin(angles)))
            add(pv.Spline(arch,80).tube(radius=.045),paint,1,.35,.3)
        add(pv.Box(bounds=(-1.13,.70,side*.85-.035,side*.85+.035,.39,.49)), '#26313a')
        add(pv.Sphere(center=(-2.13,side*.63,.91),radius=1).scale((.055,.20,.085)), '#a81525')
    add(pv.Box(bounds=(-2.19,-2.10,-.57,.57,.48,.59)), '#28323b')
    # EV battery pack below floor, with visible segmented modules.
    add(pv.Box(bounds=(-1.25,1.10,-0.55,0.55,0.27,0.43)), '#253746', 1.0, metallic=0.35)
    for xx in np.linspace(-1.05,0.90,6):
        add(pv.Box(bounds=(xx-0.11,xx+0.11,-0.48,0.48,0.30,0.41)), '#536d7e', 1.0)

    # Front e-drive: motor casing, stator stack, end bells, rotor shaft and reduction gearbox.
    motor = add(pv.Cylinder(center=(1.10,0,0.83), direction=(0,1,0),
                            radius=0.34, height=0.68, resolution=64),
                '#c5cbd0', 1.0, metallic=0.82, roughness=0.22)
    add(pv.Cylinder(center=(1.10,-0.36,0.83), direction=(0,1,0),
                    radius=0.31, height=0.08, resolution=48), '#8c9aa5', 1.0, metallic=0.8)
    add(pv.Cylinder(center=(1.10,0.36,0.83), direction=(0,1,0),
                    radius=0.31, height=0.08, resolution=48), '#8c9aa5', 1.0, metallic=0.8)
    # Circumferential cooling ribs on motor housing.
    for yy in np.linspace(-0.27,0.27,9):
        add(pv.Cylinder(center=(1.10,yy,0.83), direction=(0,1,0),
                        radius=0.355, height=0.025, resolution=48), '#687985', 1.0, metallic=0.75)
    add(pv.Cylinder(center=(1.10,0,0.83), direction=(0,1,0),
                    radius=0.16, height=0.86, resolution=40), '#d18a32', 1.0, metallic=0.75)
    # Gear reduction housing and differential.
    add(pv.Sphere(center=(1.55,0,0.78), radius=0.32, theta_resolution=32, phi_resolution=24),
        '#7c8994', 1.0, metallic=0.65)
    add(pv.Cylinder(center=(1.58,0,0.78), direction=(0,1,0),
                    radius=0.18, height=0.72, resolution=40), '#aeb8c0', 1.0, metallic=0.7)
    # Orange high-voltage cables visibly route from battery to inverter/motor.
    for side in (-1,1):
        cable = pv.Spline(np.array([[0.25,side*0.40,0.48],[0.45,side*0.48,0.58],
                                    [0.72,side*0.42,0.70],[0.92,side*0.34,0.76]]), 40)
        add(cable, '#f28c28', 1.0, metallic=0.25)
    # Inverter module with warning-colored top.
    add(pv.Box(bounds=(0.30,0.78,-0.34,0.34,0.72,1.02)), '#536575', 1.0, metallic=0.45)
    add(pv.Box(bounds=(0.34,0.74,-0.30,0.30,1.02,1.06)), '#e2a52c', 1.0, metallic=0.35)

    # Half shafts to the front wheels.
    for side in (-1,1):
        add(pv.Cylinder(center=(1.52,side*0.58,0.43), direction=(0,1,0),
                        radius=0.055, height=0.55, resolution=24), '#c7d0d9', 1.0, metallic=0.7)

    # Wheels: rubber, metallic rims, hub, spokes and brake discs.
    for front in (False, True):
        wx = 1.13665 if front else -1.56357
        for side in (-1,1):
            wy = side * 0.78
            wheel_parts = []
            tire = pv.Cylinder(center=(0,0,0), direction=(0,1,0), radius=WHEEL_RADIUS,
                               height=0.23, resolution=64)
            rim = pv.Cylinder(center=(0,side*0.125,0), direction=(0,1,0),
                              radius=0.225, height=0.035, resolution=48)
            disc = pv.Cylinder(center=(0,side*0.15,0), direction=(0,1,0),
                               radius=0.16, height=0.018, resolution=40)
            hub = pv.Cylinder(center=(0,side*0.17,0), direction=(0,1,0),
                              radius=0.065, height=0.04, resolution=32)
            wheel_parts.append(plotter.add_mesh(tire, color='#101418', smooth_shading=True))
            wheel_parts.append(plotter.add_mesh(rim, color='#aeb9c3', smooth_shading=True, metallic=0.8))
            wheel_parts.append(plotter.add_mesh(disc, color='#59636d', smooth_shading=True, metallic=0.6))
            wheel_parts.append(plotter.add_mesh(hub, color='#e0e5e9', smooth_shading=True, metallic=0.8))
            for angle in np.linspace(0,2*math.pi,10,endpoint=False):
                direction=np.array([math.cos(angle),0,math.sin(angle)])
                a=direction*0.07; b=direction*0.205
                a[1]=b[1]=side*0.18
                wheel_parts.append(plotter.add_mesh(pv.Line(a,b),color='#344653',line_width=5))
            marker=pv.Sphere(radius=0.035,center=(0.30,side*0.18,0),theta_resolution=12,phi_resolution=12)
            wheel_parts.append(plotter.add_mesh(marker,color='#f3c85e'))
            wheels.append({'actors':wheel_parts,'x':wx,'y':wy,'front':front})
    return rigid, wheels, motor, hood


def interpolated(d, key, t):
    return float(np.interp(t, d['time_s'], d[key]))


def render_one(code, source, outdir, fps, duration, quality, camera_mode):
    import pyvista as pv
    import vtk
    d = load_csv(source)
    outdir.mkdir(parents=True, exist_ok=True)
    suffix = '_Fixed' if camera_mode == 'fixed' else ''
    dest = outdir / f'V75_{NAMES[code]}_3D{suffix}.mp4'
    pv.global_theme.allow_empty_mesh = True
    plotter = pv.Plotter(off_screen=True, window_size=(1920, 1080) if quality == 'high' else (1280, 720))
    plotter.set_background('#c8e0ef')
    add_road(plotter)
    xyz = np.column_stack((d['x_m'], d['y_m'], np.full_like(d['x_m'], 0.075)))
    plotter.add_mesh(pv.lines_from_points(xyz), color='#ffb347', line_width=4, render_lines_as_tubes=True)
    xx_ref = np.linspace(float(np.min(d['x_m']))-10, float(np.max(d['x_m']))+10, 500)
    ref_xyz = np.column_stack((d['x_m'], d['roadY_m'], np.full_like(d['x_m'], .065))) if 'roadY_m' in d else np.column_stack((xx_ref, road_y(xx_ref), np.full_like(xx_ref, 0.065)))
    plotter.add_mesh(pv.lines_from_points(ref_xyz), color='#42b7ff', line_width=3)
    rigid, wheels, motor_actor, hood = build_vehicle(plotter)
    motor_actor.SetVisibility(False)
    t0 = float(d['time_s'][0]); t1 = float(d['time_s'][-1])
    end = min(t1, t0 + duration) if duration > 0 else t1
    frame_times = np.arange(t0, end + 1e-8, 1/fps)
    if len(frame_times) < 2:
        raise ValueError('Duration too short')

    # Wheel spin from measured longitudinal speed integrated over time.
    # This assumes negligible longitudinal wheel slip; it is not a wheel-speed sensor trace.
    ts = d['time_s']
    vx = d['vx_mps']
    spin = np.zeros(len(ts))
    spin[1:] = np.cumsum(0.5*(vx[1:]+vx[:-1])*np.diff(ts)/WHEEL_RADIUS)
    yaw_series = np.unwrap(d['yaw_rad'])
    steer_key = next((key for key in ('steer_rad', 'steerAngle_rad', 'delta_rad', 'steering_rad') if key in d), None)

    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    import os
    fonts = [Path(os.environ.get('WINDIR', 'C:/Windows'))/'Fonts'/n for n in ('msyh.ttc','msyh.ttf','simhei.ttf','simsun.ttc')]
    fonts += [Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')]
    font_path = next((p for p in fonts if p.is_file()), None)
    if font_path is None:
        plotter.close()
        raise RuntimeError('Chinese font not found / 未找到中文字体，请安装微软雅黑')
    width,height=plotter.window_size
    scale=width/1920
    font=ImageFont.truetype(str(font_path),round(30*scale))
    heading=ImageFont.truetype(str(font_path),round(34*scale))
    writer=imageio.get_writer(str(dest),fps=fps,codec='libx264',quality=8,macro_block_size=2)
    def overlay(frame, blocks):
        im=Image.fromarray(frame).convert('RGBA'); layer=Image.new('RGBA',im.size)
        draw=ImageDraw.Draw(layer); pad=round(18*scale); margin=round(24*scale)
        for lines,right,top,accent in blocks:
            sizes=[draw.textbbox((0,0),line,font=heading if j==0 else font) for j,line in enumerate(lines)]
            w=max(b[2]-b[0] for b in sizes)+2*pad
            step=round(43*scale); h=step*len(lines)+2*pad
            x=width-margin-w if right else margin; y=round(top*height)
            draw.rounded_rectangle((x,y,x+w,y+h),radius=round(10*scale),fill=(12,25,39,235),outline=accent,width=max(2,round(2*scale)))
            for j,line in enumerate(lines):
                draw.text((x+pad,y+pad+j*step),line,font=heading if j==0 else font,fill=accent if j==0 else (245,248,252,255))
        return np.asarray(Image.alpha_composite(im,layer).convert('RGB'))
    deviation_mesh = pv.Line((0, 0, 0.11), (0, 0, 0.11))
    deviation_actor = plotter.add_mesh(deviation_mesh, color='#ff4040', line_width=6, render_lines_as_tubes=True)

    # Perspective composition: return to the original chase-style view.
    # The camera tracks the car, keeping the vehicle large while retaining enough road ahead
    # to judge lateral deviation. The optional overview mode remains available on request.
    start_x = float(d['x_m'][0])
    if camera_mode == 'overview':
        xmin, xmax = float(np.min(d['x_m'])), float(np.max(d['x_m']))
        ymin, ymax = float(np.min(d['y_m'])), float(np.max(d['y_m']))
        cx, cy = 0.5*(xmin+xmax), 0.5*(ymin+ymax)
        span = max(xmax-xmin, ymax-ymin, 80.0)
        plotter.camera_position = [(cx, cy-0.24*span, 1.20*span),
                                   (cx, cy, 0.0), (1, 0, 0)]
    elif camera_mode == 'fixed':
        xcam = start_x + 35.0
        ycam = float(road_y(xcam)) - 25.0
        plotter.camera_position = [(xcam, ycam, 19.0),
                                   (xcam+5.0, float(road_y(xcam+5.0)), 0.4), (0, 0, 1)]

    plotter.show(auto_close=False, interactive=False)
    for i, tt in enumerate(frame_times):
        x = interpolated(d, 'x_m', tt)
        y = interpolated(d, 'y_m', tt)
        yaw = float(np.interp(tt, ts, yaw_series))
        speed = interpolated(d, 'vx_mps', tt)*3.6
        torque = interpolated(d, 'motorTorque_Nm', tt)
        err = interpolated(d, 'lateralError_m', tt)
        spin_angle = float(np.interp(tt, ts, spin))
        steer_angle = interpolated(d, steer_key, tt) if steer_key else 0.0

        body = vtk.vtkTransform()
        body.PostMultiply()
        body.RotateZ(math.degrees(yaw))
        body.Translate(x, y, 0)  # PostMultiply: rotation then world translation
        for actor in rigid:
            actor.SetUserMatrix(body.GetMatrix())

        for wheel in wheels:
            # Wheel local rotation -> wheel center -> vehicle yaw -> world translation.
            wt = vtk.vtkTransform()
            wt.PostMultiply()
            wt.RotateY(math.degrees(spin_angle))
            if wheel['front'] and steer_key:
                wt.RotateZ(math.degrees(steer_angle))
            wt.Translate(wheel['x'], wheel['y'], WHEEL_RADIUS)
            wt.RotateZ(math.degrees(yaw))
            wt.Translate(x, y, 0)
            for actor in wheel['actors']:
                actor.SetUserMatrix(wt.GetMatrix())

        def val(key):
            return interpolated(d,key,tt) if key in d else None
        def fmt(key,unit='',factor=1):
            v=val(key)
            return f'{v*factor:.1f} {unit}' if v is not None else 'N/A'
        cap,demag=val('torqueCapacity'),val('demagRatio')
        active_c=cap is not None and cap<.999
        active_d=demag is not None and demag<.999
        active=active_c or active_d
        hood.GetProperty().SetOpacity(1.)
        motor_actor.GetProperty().SetColor(*((.95,.12,.08) if active_c else (.72,.22,.88) if active_d else (.55,.65,.70)))
        labels={'A':'Normal / 正常','B':'Hill & low grip / 坡道低附着','C':'Torque fault & delay / 转矩故障与时滞','D':'15% demagnetization / 15%退磁'}
        if active_c: fault='Torque capacity loss / 转矩能力损失'; accent=(255,100,90,255)
        elif active_d: fault='Demagnetization / 永磁体退磁'; accent=(210,150,255,255)
        elif code=='B': fault='Road/load constraint / 道路负载约束'; accent=(255,178,88,255)
        elif code in ('C','D') and (cap is None or demag is None): fault='Fault data unavailable / 故障数据缺失'; accent=(255,178,88,255)
        else: fault='No active motor fault / 电机无活动故障'; accent=(110,230,160,255)
        blocks=[(['VEHICLE / 整车状态',labels[code],f'Time / 时间: {tt:.2f} s',f'Speed / 车速: {speed:.1f} km/h',f'Lateral error / 横向误差: {err:+.3f} m',f'Position / 纵向位置: {x:.1f} m','Blue / 蓝色: Reference / 参考','Orange / 橙色: Actual / 实际','Red / 红色: Lateral gap / 横向距离'],False,.025,(112,202,255,255)),
                (['FAULT STATUS / 故障状态',fault],True,.025,accent),
                (['MOTOR / 电机诊断',f'Command / 指令转矩: {fmt("torqueCmd_Nm","Nm")}',f'Actual / 实际转矩: {torque:.1f} Nm',f'Capacity / 转矩能力: {fmt("torqueCapacity","%",100)}',f'Flux / 永磁磁链: {fmt("psiF_Wb","mWb",1000)}',f'Flux ratio / 磁链比例: {fmt("demagRatio","%",100)}',f'Current / 电流 Id: {fmt("id_A","A")}',f'Current / 电流 Iq: {fmt("iq_A","A")}',f'Wheel force / 前轴驱动力: {fmt("frontFx_N","N")}',f'Grip / 附着利用率: {fmt("frontGripUtil","%",100)}'],True,.18,accent)]
        new_line = pv.Line((x, (val("roadY_m") if "roadY_m" in d else float(road_y(x))), 0.11), (x, y, 0.11))
        deviation_actor.GetMapper().SetInputData(new_line)
        deviation_actor.GetMapper().Update()
        if camera_mode == 'follow':
            # Road-aligned orthographic view: longitudinal up, lateral across.
            # Camera follows longitudinal position only, never the vehicle lateral error.
            anchor = x + 8.0
            yc = float(np.interp(tt, ts, d['roadY_m'])) if 'roadY_m' in d else float(road_y(x))
            plotter.camera_position = [(anchor-12., yc, 65.),
                                       (anchor, yc, 0.), (1,0,0)]
            plotter.enable_parallel_projection()
            plotter.camera.parallel_scale = 25.0
            plotter.reset_camera_clipping_range()
        plotter.render()
        writer.append_data(overlay(plotter.screenshot(return_img=True),blocks))
        if i % max(1, len(frame_times)//8) == 0:
            print(f'{code}: {i+1}/{len(frame_times)} frames', flush=True)
    writer.close()
    plotter.close()
    print('Saved:', dest)
    if not steer_key:
        print('Note: CSV has no steering angle; front wheel steering remains zero (no invented steering).')
    print('Note: wheel spin is estimated from longitudinal vehicle speed assuming no wheel slip.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=['A', 'B', 'C', 'D', 'all'], default='A')
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--duration', type=float, default=0, help='0 = full simulation')
    parser.add_argument('--quality', choices=['standard', 'high'], default='standard')
    parser.add_argument('--camera', choices=['overview', 'follow', 'fixed'], default='follow')
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument('--outdir', type=Path, default=None)
    parser.add_argument('--data-dir', type=Path, default=None, help='Exact folder containing scenario CSV files')
    args = parser.parse_args()
    if not 1 <= args.fps <= 60:
        parser.error('--fps must be 1..60')
    if args.duration < 0:
        parser.error('--duration must be >= 0')
    project = args.project.resolve()
    outdir = args.outdir or project / 'V75_3D_Results'
    codes = list(NAMES) if args.scenario == 'all' else [args.scenario]

    # V75 AI Copilot stores each completed run under results/AI_Copilot/<timestamp>.
    # Prefer the newest folder containing all four scenario CSVs; no MATLAB rerun is needed.
    results_root = project / 'results' / 'V75_Final'
    if not results_root.is_dir():
        results_root = project / 'results' / 'AI_Copilot'
    filename_map = {
        'A': 'V75_NissanLeaf2020_A_Normal.csv',
        'B': 'V75_NissanLeaf2020_B_Hill_Load_LowGrip.csv',
        'C': 'V75_NissanLeaf2020_C_TorqueFault_Delay.csv',
        'D': 'V75_NissanLeaf2020_D_Demag15.csv',
    }
    candidates = []
    if args.data_dir is not None:
        source_dir = args.data_dir.resolve()
        missing = [fn for fn in filename_map.values() if not (source_dir / fn).is_file()]
        if missing:
            parser.error(f'Missing scenario CSV files in {source_dir}: {missing}')
        candidates = [source_dir]
    elif results_root.is_dir():
        for folder in results_root.iterdir():
            if folder.is_dir() and all((folder / fn).is_file() for fn in filename_map.values()):
                candidates.append(folder)
    if not candidates:
        parser.error(
            f'Could not find a complete V75 four-scenario run under {results_root}. '
            'Expected the four V75_NissanLeaf2020_*.csv files in one timestamp folder.'
        )
    source_dir = max(candidates, key=lambda folder: folder.stat().st_mtime)
    print(f'Using V75 data folder: {source_dir}', flush=True)
    print('No MATLAB rerun required; rendering existing CSV data.', flush=True)

    for code in codes:
        source = source_dir / filename_map[code]
        render_one(code, source, outdir, args.fps, args.duration, args.quality, args.camera)


if __name__ == '__main__':
    main()
