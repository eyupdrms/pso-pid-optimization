function c=bench_case(scenario)
% Robot model is SI. Only firmware boundaries use degrees and Hz.
if nargin==0, scenario='arti3'; end
c.name=char(scenario); c.p=robot_parameters();
c.h=0.0005; c.Ts=0.005; c.duration=2.5;
c.kp=80; c.ki=0; c.kd=5; c.maxF=1200; c.maxA=4000; c.tau=0.25;
c.zero=c.p.eq; c.trim=0; c.initialDeg=3; c.sensorTau=0.0048;
c.sigmaA=0; c.sigmaG=0; c.bias=0; c.force=0; c.gap=[Inf Inf];
c.ideal=false; c.testTorque=0; c.limit=deg2rad(15);
switch c.name
    case 'arti1', c.initialDeg=1;
    case 'arti3'
    case 'eksi3', c.initialDeg=-3;
    case 'arti5', c.initialDeg=5;
    case 'arti10', c.initialDeg=10;
    case 'itme', c.initialDeg=0; c.force=8;
    case 'gurultu', c.sigmaA=0.08; c.sigmaG=deg2rad(0.4);
    case 'bias', c.bias=deg2rad(0.4);
    case 'kisa', c.gap=[0.10 0.11];
    case 'duraklama', c.gap=[0.10 0.13];
    case 'kayip', c.gap=[0.10 0.22];
    case '100Hz', c.Ts=0.010;
    case 'inceAdim', c.h=0.00025;
    case 'sonum', c.p.motorDamp=0.8;
    case 'ideal', c.ideal=true; c.testTorque=0.3; c.initialDeg=0; c.kp=0; c.kd=0;
    case 'tijDuyarlilik'
        % Compare against the previous, unscaled CAD mass at the same length.
        c.p=robot_parameters(c.p.rodMassCAD);
    otherwise, error('Bilinmeyen deney %s',scenario);
end
c.initialTheta=c.zero+deg2rad(c.initialDeg);
c.x0=[0;0;c.initialTheta;0;0;0];
c.noise=randn(RandStream('mt19937ar','Seed',6050),3,ceil(c.duration/c.Ts)+2);
end
