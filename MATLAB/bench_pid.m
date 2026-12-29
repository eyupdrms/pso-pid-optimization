function [out,next]=bench_pid(e,rate,dt,state,c)
% Firmware.cpp balanceStep. Degrees, deg/s, Hz, Hz/s; state=[integral;vel].
dt=min(dt,0.010);
P=c.kp*e; D=c.kd*rate; candidate=0;
if c.ki>0
    bound=0.25*c.maxF/c.ki;
    % Optional offline sensitivity test. Stock BENCH firmware uses 25%.
    if isfield(c,'benchICap'), bound=min(bound,c.benchICap/c.ki); end
    candidate=max(-bound,min(bound,state(1)+e*dt));
end
raw=P+D+c.ki*candidate;
if (raw>c.maxF && e>0) || (raw< -c.maxF && e<0), candidate=state(1); end
neutral=abs(e)<0.15 && abs(rate)<1;
if neutral, candidate=0; end
I=c.ki*candidate;
target=max(-c.maxF,min(c.maxF,P+I+D));
if neutral, target=0; end
delta=c.maxA*dt;
vel=max(-c.maxF,min(c.maxF,state(2)+max(-delta,min(delta,target-state(2)))));
out=[P;I;D;target;vel;double(abs(P+I+D)>c.maxF);double(abs(target-state(2))>delta)];
next=[candidate;vel];
end
