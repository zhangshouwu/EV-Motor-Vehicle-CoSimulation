function u = v4_vehicle_controller_R2_BFix3_Frenet(z,p)
% B-only curvature feedforward + Frenet feedback + yaw-rate-error feedback.
X=z(1); Y=z(2); psi=z(3); vx=z(4);
[eY,ePsi,~,~,~,kappa,~,~]=v4_path_projection(X,Y,psi,p);
L=p.lf+p.lr;
deltaFF=atan(L*kappa);
rRef=vx*kappa;
r=z(6);
deltaFB=p.Ky*eY+p.Kpsi*ePsi-p.Kr*(r-rRef);
delta=min(max(deltaFF+deltaFB,-p.deltaMax),p.deltaMax);
Tcmd=p.Kv*(p.vTarget-vx);
Tcmd=min(max(Tcmd,p.Tmin),p.Tmax);
u=[Tcmd;delta];
end
