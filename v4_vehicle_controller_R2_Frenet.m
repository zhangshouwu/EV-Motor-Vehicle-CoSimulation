function u = v4_vehicle_controller_R2_Frenet(z,p)
% Baseline feedback controller using nearest-point Frenet errors.
X=z(1); Y=z(2); psi=z(3); vx=z(4); r=z(6);
[eY,ePsi,~,~,~,~,~,~]=v4_path_projection(X,Y,psi,p);
delta=p.Ky*eY+p.Kpsi*ePsi-p.Kr*r;
delta=min(max(delta,-p.deltaMax),p.deltaMax);
Tcmd=p.Kv*(p.vTarget-vx);
Tcmd=min(max(Tcmd,p.Tmin),p.Tmax);
u=[Tcmd;delta];
end
