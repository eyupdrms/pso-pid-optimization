function [delay,Y]=pso22_turn(X,c)
% Delay from the physical input's zero crossing until sustained reverse command.
% Negative lead times are counted as zero. No reversal in window costs 1 s.
dt=c.Ts; t=(0:dt:5)'; u=max(0,min(1,(t-4)/.2)); ang=.5*cos(pi*u); rad=-.5*pi/.2*sin(pi*u);
kp=X(:,1);ki=X(:,2);kd=X(:,3);cap=min(X(:,4),c.maxF/4);
d=dt./(dt+X(:,5)*.001);delta=c.maxA*dt;vel=kp*0;I=vel;gyro=vel;
last=zeros(size(vel)); if nargout>1,Y=zeros(numel(t),size(X,1)+2);end
for k=1:numel(t)
    e=ang(k);gyro=gyro+d.*(rad(k)-gyro);P=kp*e;D=kd.*gyro;pd=P+D;
    neutral=abs(e)<.15 & abs(gyro)<1;
    reset=abs(pd)>=50 & pd.*I<0 & (e*I<0 | abs(I)>=40);
    I(neutral|reset|ki==0|cap==0)=0;
    trial=min(cap,max(-cap,I+ki*e*dt));raw=P+trial+D;
    req=min(c.maxF,max(-c.maxF,raw));di=trial-I;
    holdI=(raw-req).*di>0 | (abs(req-vel)>delta & (req-vel).*di>0) | (abs(pd)>=50 & pd.*di<0);
    write=~neutral & (~holdI | abs(trial)<abs(I));I(write)=trial(write);
    target=min(c.maxF,max(-c.maxF,P+I+D));target(neutral)=0;
    vel=vel+min(delta,max(-delta,target-vel));
    last(vel>=0)=t(k);
    if nargout>1,Y(k,:)=[t(k) e vel'];end
end
delay=min(1,max(0,last+dt-4.1));delay(last>4.9)=1;
end
