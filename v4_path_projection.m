function [eY, ePsi, xRef, yRef, psiRef, kappa, segIdx, sRef] = v4_path_projection(X,Y,psi,p)
%V4_PATH_PROJECTION Nearest-point Frenet projection onto a sampled reference path.
% eY sign follows the legacy controller convention: positive when vehicle
% lies to the right/below the path on a straight +X segment.
% The nearest point is found on each polyline segment, not by matching X.
rx=p.roadX(:); ry=p.roadY(:);
dx=diff(rx); dy=diff(ry);
L2=dx.^2+dy.^2;
if any(L2<=eps), error('V41R2:InvalidRoad','Road contains a zero-length segment.'); end
qx=X-rx(1:end-1); qy=Y-ry(1:end-1);
a=(qx.*dx+qy.*dy)./L2;
a=max(0,min(1,a));
px=rx(1:end-1)+a.*dx;
py=ry(1:end-1)+a.*dy;
d2=(X-px).^2+(Y-py).^2;
[~,segIdx]=min(d2);
xRef=px(segIdx); yRef=py(segIdx);
psiRef=atan2(dy(segIdx),dx(segIdx));
% Signed normal distance: positive to the left of path.
eNormal=-(X-xRef)*sin(psiRef)+(Y-yRef)*cos(psiRef);
eY=-eNormal;
ePsi=atan2(sin(psiRef-psi),cos(psiRef-psi));
sCum=[0;cumsum(hypot(dx,dy))];
sRef=sCum(segIdx)+a(segIdx)*sqrt(L2(segIdx));
% Smooth curvature estimate from heading change over arc length.
if numel(rx)>=3
    psiSeg=unwrap(atan2(dy,dx));
    sMid=(sCum(1:end-1)+sCum(2:end))/2;
    if numel(psiSeg)>=2
        kSeg=gradient(psiSeg,sMid);
        kappa=kSeg(segIdx);
    else
        kappa=0;
    end
else
    kappa=0;
end
if ~isfinite(kappa), kappa=0; end
end
