function ev_run_v75_NissanLeaf2020_R1(out,limit)
% Experimental B工况 combined-slip-aware traction reserve; A/C/D retain baseline logic.
% Resolve code folder and active config folder separately.
codeRoot=fileparts(mfilename('fullpath'));
addpath(codeRoot);
configPath=fullfile(codeRoot,'V75_NissanLeaf2020_Config.json');
cfg=jsondecode(fileread(configPath));
hCG=cfg.vehicle_metadata.test_condition.cg_height_m;
if ~isfinite(hCG)||hCG<=0, error('V75R1:InvalidCG','Invalid measured CG height.'); end
if numel(cfg.scenarios)~=4, error('V75:ScenarioCount','Expected exactly four scenarios.'); end
if ~isfolder(out), mkdir(out); end
fprintf('V75-R1 Nissan LEAF 2020 | dynamic longitudinal load transfer | Frenet BFix3: B-only curvature feedforward + combined-slip traction reserve; A/C/D baseline. tauMotor is metadata only.\n');
for k=1:min(limit,4)
 sc=cfg.scenarios(k);
 p=V74_LoadConfig(configPath,fullfile(codeRoot,char(sc.road_csv)));
 p.hCG=hCG;
 keys=fieldnames(sc.overrides); for j=1:numel(keys), p.(keys{j})=sc.overrides.(keys{j}); end
 % Match the R0 yaw-inertia rule exactly:
 % default A/C/D keep Iz=2000 from V71_DefaultParams;
 % only the loaded B case scales Iz with its mass override.
 if isfield(sc.overrides,'m'), p.Iz=2000*p.m/1500; end
 if isfield(sc.overrides,'mu'), p.roadMu(:)=p.mu; end
 if isfield(sc.overrides,'grade'), p.roadGrade(:)=p.grade; end
 p.vInitial=0; dt=1e-5; stride=100; N=2400000; z=[0;0;0;p.vInitial;0;0]; w=p.gear*p.vInitial/p.Rw; x=[0;0;w]; integ=zeros(2,1); u=zeros(2,1); ir=u; tr=0; delta=0; cmd=0; cap=1; mu=p.mu; grade=p.grade; yr=0;
 J=.12+2*1.2/p.gear^2; Cx=80000; % assumed front axle stiffness and wheel inertia
 A=zeros(N/stride+1,52); E=zeros(1,4); history=zeros(N/stride+1,2); delay=round(p.delay_s/(dt*stride));
 axLong=0; FzfDynamic=p.m*p.g*p.lr/(p.lf+p.lr);
 FzfStatic=p.m*p.g*p.lr/(p.lf+p.lr);
 FyReq0=0; FyReserve=0; FxBudgetStatic=0; FxBudgetDynamic=0;
 torqueCapStatic=0; torqueCapDynamic=0;
 FzrDynamic=p.m*p.g*p.lf/(p.lf+p.lr);
 for n=0:N
  t=n*dt;
  if mod(n,stride)==0
   q=n/stride+1; if k==2, c=v4_vehicle_controller_R2_BFix3_Frenet(z,p); else, c=v4_vehicle_controller_R2_Frenet(z,p); end; history(q,:)=c(:).'; c=history(max(1,q-delay),:); if q<=delay,c=[0 0];end
   cmd=c(1); delta=c(2); cap=1; if t>=p.faultTime,cap=p.torqueCapacity;end
   % Interpolate local road conditions before calculating traction limits.
   [eYlog,~,~,yr,~,~,~,~]=v4_path_projection(z(1),z(2),z(3),p);
   yr=yr;
   mu=interp1(p.roadX,p.roadMu,min(max(z(1),p.roadX(1)),p.roadX(end)));
   grade=interp1(p.roadX,p.roadGrade,min(max(z(1),p.roadX(1)),p.roadX(end)));
   vf0=z(4)*cos(delta)+(z(5)+p.lf*z(6))*sin(delta);
   slip0=(x(3)*p.Rw/p.gear-vf0)/max(abs(vf0),1);
   tcs=max(0,min(1,(0.15-slip0)/0.08));
   overspeed=max(0,min(1,(12000-abs(x(3))*30/pi)/1000));
   torqueAvailable=min(max(cmd,0),p.Tmax*cap);
   % Diagnostic decomposition values (B-only; zero means not applicable).
   FyReq0=0; FyReserve=0; FxBudgetStatic=0; FxBudgetDynamic=0;
   torqueCapStatic=0; torqueCapDynamic=0;
   % B-only combined-slip reserve:
   % reserve front-axle friction capacity for the lateral force requested
   % by the current steering/slip-angle state, then limit drive torque.
   % A/C/D intentionally retain the original R2 torque path.
   if k==2
    % Preview road curvature from the configured reference path.
    roadSlope=gradient(p.roadY,p.roadX);
    roadSecond=gradient(roadSlope,p.roadX);
    roadKappa=roadSecond./(1+roadSlope.^2).^(3/2);
    kappaNow=interp1(p.roadX,roadKappa, ...
        min(max(z(1),p.roadX(1)),p.roadX(end)),'linear');
    % Steady-state bicycle-model front lateral-force demand.
    ayReq=z(4)^2*kappaNow;
    FyReq0=p.m*ayReq*p.lr/(p.lf+p.lr);
    Fzf0=FzfDynamic;
    fm0=mu*Fzf0;
    FyReserve=min(abs(FyReq0),0.999*fm0);
    % Matched static-vs-dynamic decomposition: same mu and same lateral
    % reserve, changing only the front normal load used by the friction circle.
    fmStatic=mu*FzfStatic;
    FyReserveStatic=min(abs(FyReq0),0.999*fmStatic);
    FxBudgetStatic=sqrt(max(fmStatic^2-FyReserveStatic^2,0));
    FxBudgetDynamic=sqrt(max(fm0^2-FyReserve^2,0));
    torqueCapStatic=FxBudgetStatic*p.Rw/(p.gear*p.eta);
    torqueCapDynamic=FxBudgetDynamic*p.Rw/(p.gear*p.eta);
    torqueCurveCap=torqueCapDynamic;
    torqueAvailable=min(torqueAvailable,torqueCurveCap);
   end
   tr=v4_speed_controller_R2(0,x,0,0,torqueAvailable*tcs*overspeed);
  end
  % Actual PMSM flux used by BOTH plant and controller (D case: 15% demag after 4 s).
  psiF=.095; if k==4 && t>=4, psiF=.095*.85; end
  if mod(n,stride)==0, ir=v4_current_reference_R2(tr,x); end
  if mod(n,10)==0
   [u,integ]=v4_current_controller_R2(ir,x,integ,400,psiF);
  end
  id=x(1); iq=x(2); w=x(3); Te=6*(psiF*iq-.00024*id*iq);
  vx=z(4); vy=z(5); r=z(6); vf=vx*cos(delta)+(vy+p.lf*r)*sin(delta); slip=(w*p.Rw/p.gear-vf)/max(abs(vf),1);
  % Quasi-static longitudinal load transfer. Use previous integration-step ax
  % to avoid an algebraic loop; the same axle loads feed tire and torque limits.
  L=p.lf+p.lr;
  FzfDynamic=p.m*p.g*p.lr/L-p.m*axLong*p.hCG/L;
  FzfDynamic=min(max(FzfDynamic,0.05*p.m*p.g),0.95*p.m*p.g);
  FzrDynamic=p.m*p.g-FzfDynamic;
  Fzf=FzfDynamic; Fzr=FzrDynamic; fm=mu*Fzf;
  Fx=min(max(Cx*slip,-fm),fm);
  Fy=p.Cf*(delta-atan2(vy+p.lf*r,max(vx,.5)));
  Fy=min(max(Fy,-sqrt(max(fm^2-Fx^2,0))),sqrt(max(fm^2-Fx^2,0)));
  Fr=min(max(-p.Cr*atan2(vy-p.lr*r,max(vx,.5)),-mu*Fzr),mu*Fzr);
  Fgrade=p.m*p.g*sin(atan(grade));
  resist=.5*p.rho*p.CdA*vx*abs(vx)+p.m*p.g*p.Crr*cos(atan(grade))*tanh(vx/.1)+Fgrade;
  loadT=Fx*p.Rw/p.gear; if loadT*w>=0,loadT=loadT/p.eta;else,loadT=loadT*p.eta;end
  Pe=1.5*dot(u,x(1:2)); Pcu=1.5*.008*(id^2+iq^2); Pmech=Te*w; Pdrag=.002*w^2; Pgear=loadT*w-Fx*w*p.Rw/p.gear; Pslip=Fx*(w*p.Rw/p.gear-vf);
  Wmag=.75*(.00014*id^2+.00038*iq^2); Wrot=.5*J*w^2;
  if mod(n,stride)==0
   A(q,:)=[t,z.',Te,delta,cmd,tr,Fx,Fy,Fr,eYlog,yr,cap,Fgrade,hypot(Fx,Fy)/max(fm,1),w*30/pi,id,iq,Pe,u.',slip,Pmech,Pcu,Pdrag,Pgear,Pslip,Wmag,Wrot,E(1)-Wmag,E(2)-Wrot,psiF,psiF/.095, ...
      p.hCG,axLong,FzfDynamic,FzrDynamic,mu*FzfDynamic,mu*FzrDynamic,Fx,torqueAvailable, ...
      FzfStatic,FzfDynamic-FzfStatic,FxBudgetStatic,FxBudgetDynamic,torqueCapStatic,torqueCapDynamic,FxBudgetDynamic-FxBudgetStatic];
   assert(all(isfinite(A(q,:))),'Nonfinite coupled state at %.6f s',t);
  end
  if n==N,break;end
  E=E+dt*[Pe-Pcu-Pmech,Pmech-Pdrag-loadT*w,Pe,Pmech];
  dz=[vx*cos(z(3))-vy*sin(z(3));vx*sin(z(3))+vy*cos(z(3));r; ...
      r*vy+(Fx*cos(delta)-Fy*sin(delta)-resist)/p.m; ...
      -r*vx+(Fx*sin(delta)+Fy*cos(delta)+Fr)/p.m; ...
      (p.lf*(Fx*sin(delta)+Fy*cos(delta))-p.lr*Fr)/p.Iz];
  axLong=dz(4);
  x=x+dt*[(u(1)-.008*id+4*w*.00038*iq)/.00014;(u(2)-.008*iq-4*w*(.00014*id+psiF))/.00038;(Te-loadT-.002*w)/J]; z=z+dt*dz;
 end
 names={'time_s','x_m','y_m','yaw_rad','vx_mps','vy_mps','yawRate_rps','motorTorque_Nm','steer_rad','torqueCmd_Nm','torqueLimited_Nm','frontFx_N','frontFy_N','rearFy_N','lateralError_m','roadY_m','torqueCapacity','gradeResistance_N','frontGripUtil','motorRPM','id_A','iq_A','electricalPower_W','vd_V','vq_V','slipRatio','mechanicalPower_W','copperLoss_W','motorDragLoss_W','gearLoss_W','slipLoss_W','magneticEnergy_J','rotorEnergy_J','electricalResidual_J','rotorResidual_J','psiF_Wb','demagRatio', ...
 'hCG_m','axLong_mps2','FzfDynamic_N','FzrDynamic_N','frontLongGripCapacity_N','rearLongGripCapacity_N','frontFxActual_N','torqueAvailableBeforeTCS_Nm', ...
 'FzfStatic_N','deltaFzfDynamicMinusStatic_N','FxBudgetStatic_N','FxBudgetDynamic_N','torqueCapStatic_Nm','torqueCapDynamic_Nm','deltaFxBudgetDynamicMinusStatic_N'};
 T=array2table(A,'VariableNames',names); writetable(T,fullfile(out,['V75_NissanLeaf2020_' sc.name '.csv']));
 fprintf('%s COMPLETE | mass %.1f kg | speed %.2f km/h | Frenet lateral RMSE %.4f m\n',sc.name,p.m,3.6*T.vx_mps(end),sqrt(mean(T.lateralError_m.^2)));
end
end
