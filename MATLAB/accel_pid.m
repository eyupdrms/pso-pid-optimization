function [y,state]=accel_pid(e,rate,dt,state,c)
% Pitch in degrees. State = [I contribution; STEP Hz; rate LP1; rate LP2].
dt=min(dt,0.010);
beta=dt/(c.rateTau+dt);
state(3)=state(3)+beta*(rate-state(3));
state(4)=state(4)+beta*(state(3)-state(4));
P=c.kp*e; D=c.kd*state(4); f=state(2);
candidate=max(-0.25*c.maxA,min(0.25*c.maxA,state(1)+c.ki*e*dt));
raw=P+candidate+D+c.kv*f;
if (abs(raw)>c.maxA || abs(f+raw*dt)>c.maxF) && e*raw>0
    candidate=state(1);
end
state(1)=candidate;
raw=P+candidate+D+c.kv*f;
a=max(-c.maxA,min(c.maxA,raw));
fNext=f+a*dt;
state(2)=max(-c.maxF,min(c.maxF,fNext));
y=[P;candidate;D;a;state(2);double(abs(fNext)>c.maxF);double(abs(raw)>c.maxA)];
end
