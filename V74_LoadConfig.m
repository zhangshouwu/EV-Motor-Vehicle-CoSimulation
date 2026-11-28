function p=V74_LoadConfig(configPath,roadPath)
% JSON overrides validated against V7.1 baseline. Road CSV in SI units.
p=V71_DefaultParams();
if ~isfile(configPath), error('Missing config: %s',configPath); end
cfg=jsondecode(fileread(configPath));
allowed={'m','Iz','lf','lr','Cf','Cr','Rw','gear','eta','mu','Tmax','Tmin', ...
 'tauMotor','deltaMax','vInitial','vTarget','Kv','Ky','Kpsi','Kr', ...
 'Crr','rho','CdA','grade','delay_s','faultTime','torqueCapacity','socInitial'};
if isfield(cfg,'parameters')
 names=fieldnames(cfg.parameters);
 for k=1:numel(names)
  key=names{k};
  if ~ismember(key,allowed), error('Unknown/unsupported parameter: %s',key); end
  val=cfg.parameters.(key);
  if ~isnumeric(val)||~isscalar(val)||~isfinite(val), error('Invalid numeric parameter %s',key); end
  p.(key)=double(val);
 end
end
if p.m<=0||p.Iz<=0||p.lf<=0||p.lr<=0||p.Rw<=0||p.gear<=0||p.Cf<=0||p.Cr<=0
 error('Mass, inertia, wheelbase geometry and drivetrain constants must be positive'); end
if p.mu<=0||p.mu>1.5||p.eta<=0||p.eta>1||p.tauMotor<=0||p.delay_s<0
 error('Invalid friction/efficiency/motor response/delay'); end
if p.vInitial<=0||p.vTarget<=0||p.Tmax<=0||p.Tmin>=0||p.torqueCapacity<=0||p.torqueCapacity>1
 error('Invalid speed, torque limits or fault capacity'); end
if p.socInitial<0||p.socInitial>1, error('SOC must be between 0 and 1'); end
if ~isfile(roadPath), error('Missing road CSV: %s',roadPath); end
T=readtable(roadPath,'VariableNamingRule','preserve');
req={'x_m','y_m'};
if ~all(ismember(req,T.Properties.VariableNames)), error('Road CSV must have x_m,y_m columns'); end
x=double(T.x_m(:)); y=double(T.y_m(:));
if numel(x)<2||any(~isfinite(x))||any(~isfinite(y))||any(diff(x)<=0)
 error('Road x_m must be strictly increasing, with finite x/y'); end
if x(1)>0, error('Road must start at x<=0 for current initial vehicle position'); end
if ismember('mu',T.Properties.VariableNames), mu=double(T.mu(:)); else,mu=p.mu*ones(size(x));end
if ismember('grade_percent',T.Properties.VariableNames)
 grade=double(T.grade_percent(:))/100;
else
 grade=p.grade*ones(size(x));
end
if any(~isfinite(mu))||any(mu<=0)||any(mu>1.5)||any(~isfinite(grade))||any(abs(grade)>0.35)
 error('Road mu or grade_percent outside supported bounds'); end
% Limit CSV resolution for MATLAB Function compilation speed.
if numel(x)>1500, error('Road CSV has %d points; use <=1500 points for V7.4',numel(x)); end
p.roadX=x; p.roadY=y; p.roadMu=mu; p.roadGrade=grade;
% Explicitly reserved: SOC has no influence on available battery power in V7.4.
end
