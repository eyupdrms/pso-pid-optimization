function c=v22_case(name)
% Same plant, safety thresholds and sample times as V2.1.
if nargin==0, name='arti1'; end
c=v21_case(name);
c.speed22=true;
c.kp=200; c.ki=80; c.kd=20; c.iCap=60;
c.maxF=1200; c.maxA=3000; c.pMs=0; c.dMs=0; c.iAssist=0;
end
