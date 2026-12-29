function [y,s]=speed_pi(e,rate,dt,s,c)
% Simulation only. s = [I; speed; LP1; LP2; gyroLP; dwell; signed saturation time].
dt=min(.010,dt); a=dt/(c.rateTau+dt);
s(3)=s(3)+a*(e-s(3)); s(4)=s(4)+a*(s(3)-s(4));
s(5)=s(5)+a*(rate-s(5));
if abs(e)<.15 && abs(s(5))<1
    s(6)=s(6)+dt;
else
    s(6)=0;
end
p=c.kp*s(4);
% After sustained P saturation, prevent I from refilling on return to upright.
if p*s(7)<=0 || abs(e)<.15
    s(7)=0;
end
if abs(p)>=c.maxF && abs(e)>=.15
    s(7)=sign(p)*min(c.speedPI.dwell,abs(s(7))+dt);
elseif abs(s(7))<c.speedPI.dwell
    s(7)=0;
end
% Positive internal feedback (1/s) on I, not measured wheel velocity.
% This may sustain motion until the neutral dwell completes.
i=s(1)+(c.ki*e+c.speedPI.trimGain*s(1))*dt;
if s(6)>=c.speedPI.dwell
    i=s(1)*exp(-dt*c.speedPI.decay);
    if abs(i)<.5, i=0; end
    p=0;
elseif abs(s(7))>=c.speedPI.dwell || (abs(p)>=c.maxF && p*s(1)>0)
    % At large held angles P already demands full speed. Unload same-sign I.
    i=s(1)*exp(-dt*c.speedPI.decay);
elseif abs(p+i)>c.maxF && (p+i)*(i-s(1))>0
    i=s(1);
end
s(1)=min(c.maxF,max(-c.maxF,i));
raw=p+s(1); target=min(c.maxF,max(-c.maxF,raw));
step=target-s(2); delta=dt*c.maxA;
s(2)=s(2)+max(-delta,min(delta,step));
y=[p;s(1);0;target;s(2);double(abs(raw)>c.maxF);double(abs(step)>delta)];
end
