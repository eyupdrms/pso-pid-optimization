function [y,s,flags]=speed_pid22(e,rate,dt,s,c)
% e [deg], rate [deg/s], dt [s]. State I [Hz], ramp [Hz], gyro, P1, P2, spare.
% Flags [reset; blocked] refer to this tick. No measured wheel feedback.
dt=min(dt,.010);
if c.dMs>0
    s(3)=s(3)+dt/(c.dMs*.001+dt)*(rate-s(3));
else
    s(3)=rate;
end
if c.pMs>0
    a=dt/(c.pMs*.001+dt);
    s(4)=s(4)+a*(e-s(4)); s(5)=s(5)+a*(s(4)-s(5));
else
    s(4:5)=e;
end
P=c.kp*s(5); D=c.kd*s(3); pd=P+D;
delta=c.maxA*dt; cap=min(c.iCap,.25*c.maxF);
neutral=abs(e)<.15 && abs(s(3))<1;
reverse=abs(pd)>=50 && pd*s(1)<0 && (e*s(1)<0 || abs(s(1))>=40);
if reverse || neutral || c.ki==0 || cap==0, s(1)=0; end
blocked=false;
if ~neutral && c.ki>0 && cap>0
    trial=max(-cap,min(cap,s(1)+c.ki*e*dt));
    raw=P+trial+D; request=max(-c.maxF,min(c.maxF,raw));
    di=trial-s(1);
    holdI=(raw-request)*di>0 || (abs(request-s(2))>delta && (request-s(2))*di>0) || ...
        (abs(pd)>=50 && pd*di<0);
    blocked=holdI && abs(trial)>=abs(s(1));
    if ~blocked, s(1)=trial; end
end
raw=P+s(1)+D; target=max(-c.maxF,min(c.maxF,raw));
if neutral, target=0; end
change=target-s(2);
s(2)=max(-c.maxF,min(c.maxF,s(2)+max(-delta,min(delta,change))));
y=[P;s(1);D;target;s(2);double(abs(raw)>c.maxF);double(abs(change)>delta)];
flags=[reverse;blocked];
end
