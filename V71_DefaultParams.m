function p = V71_DefaultParams()
% SI units throughout. SOC is reserved, NOT yet coupled to battery physics.
p.m=1500; p.Iz=2000; p.lf=1.4; p.lr=1.4;
p.Cf=45000; p.Cr=42000; p.Rw=0.32;
p.gear=9; p.eta=0.95; p.mu=0.85; p.g=9.81;
p.Tmax=280; p.Tmin=-180; p.tauMotor=0.15;
p.deltaMax=0.10; p.vInitial=60/3.6; p.vTarget=90/3.6;
p.Kv=120; p.Ky=0.018; p.Kpsi=0.85; p.Kr=0.35;
p.Crr=0.012; p.rho=1.225; p.CdA=0.65;
p.grade=0; % rise/run: 0.05 means 5% uphill
p.roadStart=180; p.roadLength=200; p.laneShift=3.5;
p.delay_s=0; p.faultTime=1e6; p.torqueCapacity=1;
p.socInitial=0.8; % RESERVED: no SOC/power coupling in V7.1
end
