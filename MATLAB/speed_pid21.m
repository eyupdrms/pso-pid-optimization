function [y,s]=speed_pid21(e,rate,dt,s,c)
% V2.1, degrees and seconds. [I (Hz); ramp (Hz); gyro LP; P1; P2; dwell].
dt=min(dt,.010);
s(3)=s(3)+dt/(c.dMs*.001+dt)*(rate-s(3));
a=dt/(c.pMs*.001+dt);
s(4)=s(4)+a*(e-s(4)); s(5)=s(5)+a*(s(4)-s(5));
P=c.kp*s(5); D=c.kd*s(3); delta=c.maxA*dt;
if abs(e)<.15 && abs(s(3))<1, s(6)=s(6)+dt; else, s(6)=0; end
neutral=s(6)>=.20-1e-6;
lim=min(c.iCap,.25*c.maxF);
trial=max(-lim,min(lim,s(1)+(c.ki*e+c.iAssist*s(1))*dt));
raw=P+trial+D; requested=max(-c.maxF,min(c.maxF,raw));
changeI=trial-s(1);
blocked=(raw-requested)*changeI>0 || (abs(requested-s(2))>delta && (requested-s(2))*changeI>0);
if neutral || (abs(P+D)>=c.maxF && (P+D)*s(1)>0)
    s(1)=s(1)*exp(-12*dt);
    if abs(s(1))<.5, s(1)=0; end
elseif ~blocked || abs(trial)<abs(s(1))
    s(1)=trial;
end
if neutral, P=0; D=0; end
raw=P+s(1)+D;
target=max(-c.maxF,min(c.maxF,raw));
change=target-s(2);
s(2)=max(-c.maxF,min(c.maxF,s(2)+max(-delta,min(delta,change))));
y=[P;s(1);D;target;s(2);double(abs(raw)>c.maxF);double(abs(change)>delta)];
end
