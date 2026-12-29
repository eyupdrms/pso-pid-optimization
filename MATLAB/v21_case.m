function c=v21_case(name)
% Model candidate using BENCH 694 limits. Keep V2 sensor, wheel and body models.
if nargin==0, name='arti1'; end
base=name;
if ismember(string(name),["half","small","eksi1"]), base='arti1'; end
c=rmfield(pd_case(base),'kv');
c.name=char(name);
switch c.name
    case 'half',   c.initialDeg=.5;
    case 'small',  c.initialDeg=.2;
    case {'eksi1'}, c.initialDeg=-1;
    case {'uzun','duraklama','kayip'}, c.initialDeg=1;
end
c.initialTheta=c.zero+deg2rad(c.initialDeg); c.x0(3)=c.initialTheta;
c.kp=180; c.ki=850; c.kd=2; c.maxF=1200; c.maxA=3000;
c.iCap=120; c.dMs=20; c.limit=deg2rad(6); c.travelSteps=320;
c.pMs=18; c.iAssist=2.3;
end
