function c=pd_case(name)
if nargin==0, name='arti3'; end
base=name;
if ismember(string(name),["tork2","uzun","aralik"]), base='arti3'; end
c=bench_case(base); c.name=char(name);
c.duration=5;
% P and I use degrees, D uses deg/s. Output is the STEP frequency slope (Hz/s).
c.kp=850; c.ki=0; c.kd=180; c.kv=1.6;
c.tau=1; c.innovation=deg2rad(1.5); c.rateTau=0.018;
c.pauseTime=0.025;
switch c.name
    case 'tork2', c.p.torque0=2;
    case 'uzun', c.duration=20;
    case 'aralik', c.gap=[0.10 0.115]; % 20 ms between two valid ticks
end
c.noise=randn(RandStream('mt19937ar','Seed',6050),3,ceil(c.duration/c.Ts)+2);
end
