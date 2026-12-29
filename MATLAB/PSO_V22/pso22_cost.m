function [J,R,delay]=pso22_cost(X,c,starts,duration,refine)
% Vectorized specialization of run_simulation for simultaneous particles.
% Nominal plant only, zero trim, no disturbance/noise/dropout. All five
% parameters vary, but the sample times, motor limits and protections do not.
if nargin<5,refine=2;end
assert(c.speed22 && c.pMs==0 && c.iAssist==0 && c.maxF==1200 && c.maxA==3000);
assert(c.trim==0 && c.bias==0 && c.force==0 && c.sigmaA==0 && c.sigmaG==0);
p=c.p; h=c.h; dt=c.Ts; ratio=round(dt/h); assert(ratio==10 && dt==.005);
N=size(X,1); K=numel(starts); B=repmat(X,K,1);
kp=B(:,1); ki=B(:,2); kd=B(:,3); cap=min(B(:,4),c.maxF/4); d=dt./(dt+B(:,5)*.001);
r=p.r; G=p.gear; jr=p.JrL+p.JrR; g=p.g; H=p.height; mb=p.mBody;
M=[p.totalMass+(p.JwL+p.JwR+jr*G^2)/r^2, jr*G*(1-G)/r, ...
   p.Iy+mb*(p.dx^2+H^2)-jr+jr*(1-G)^2,mb,p.dx,H,g,p.bRoll,p.fRoll,p.vSmooth,p.bAxle,G,r];
deg=180/pi; init=repelem(starts(:),N); theta0=c.zero+init/deg;
z=zeros(size(init)); v=z; th=theta0; w=z; ax=z; al=z;
fx=-g*sin(th); fz=g*cos(th); gyro=z; est=th; gyroLP=z;
I=z; vel=z; travel=z; field=z; fieldRate=z; delta=c.maxA*dt;
beta=exp(-dt/c.sensorTau); lag=exp(-h/p.driverLag); step=2*pi/p.ppr;
active=true(size(z)); risk=~active; tEnd=z+duration; n=z;
sq=z; lastOut=z; over=z; motion=z; sat=z; travelPeak=z; jitter=z;
lagSum=z;
for k=0:round(duration/dt)
    t=k*dt; err=(th-c.zero)*deg;
    travel=travel+round(vel)*dt;
    travelPeak=max(travelPeak,abs(travel));
    % Sample then update sensor delay. Same first-sample initialization.
    acc=atan2(-fx,fz); pred=est+gyro*dt;
    if k==0
        est=acc;
    else
        corr=atan2(sin(acc-pred),cos(acc-pred));
        a=hypot(fx,fz)/g;
        est=pred+dt/(c.tau+dt)*min(c.innovation,max(-c.innovation,corr)).*(a>.85 & a<1.15);
        est=atan2(sin(est),cos(est));
    end
    e=atan2(sin(est-c.zero),cos(est-c.zero))*deg;
    stop=active & (abs(err)>=6 | abs(e)>=6 | abs(travel)>=c.travelSteps);
    tEnd(stop)=t; active(stop)=false;
    if ~any(active), break; end
    gyroLP=gyroLP+d.*(gyro*deg-gyroLP);
    fx=beta*fx+(1-beta)*(cos(th).*ax-sin(th)*g+p.imuZ*al-p.imuX*w.^2);
    fz=beta*fz+(1-beta)*(sin(th).*ax+cos(th)*g-p.imuX*al-p.imuZ*w.^2);
    gyro=beta*gyro+(1-beta)*w;
    P=kp.*e; D=kd.*gyroLP; pd=P+D;
    neutral=abs(e)<.15 & abs(gyroLP)<1;
    rev=abs(pd)>=50 & pd.*I<0 & (e.*I<0 | abs(I)>=40);
    I(neutral|rev|ki==0|cap==0)=0;
    trial=min(cap,max(-cap,I+ki.*e*dt)); raw=P+trial+D;
    rq=max(-c.maxF,min(c.maxF,raw)); di=trial-I;
    holdI=(raw-rq).*di>0 | (abs(rq-vel)>delta & (rq-vel).*di>0) | (abs(pd)>=50 & pd.*di<0);
    write=~neutral & (~holdI | abs(trial)<abs(I)); I(write)=trial(write);
    target=P+I+D; speedSat=abs(target)>c.maxF;
    target=min(c.maxF,max(-c.maxF,target)); target(neutral)=0;
    lastVel=vel; vel=vel+min(delta,max(-delta,target-vel)); vel(~active)=0;
    n=n+active; sq=sq+err.^2.*active;
    lastOut(abs(err)>.25 & active)=t;
    over=max(over,max(0,-sign(init).*err).*active);
    motion=motion+abs(vel).*active;
    sat=sat+(speedSat | abs(target-lastVel)>delta).*active;
    jitter=jitter+abs(vel-lastVel).*active;
    % Time the ramp spends opposing a clear P+D request, including reversals.
    lagSum=lagSum+(abs(pd)>=50 & pd.*vel<0).*active;
    if k==round(duration/dt), break; end
    motorHz=round(vel);
    for j=1:ratio
        phase=p.electricalCycles*(round(field/step)*step-G*(z/r-th+theta0));
        dq=G*(v/r-w); available=p.torque0./sqrt(1+(dq/p.omegaKnee).^2);
        torque=2*max(-available,min(available,available.*sin(phase)+p.motorDamp*(fieldRate-dq)));
        risk=risk|(active & abs(phase)>=pi/2);
        rate=lag*fieldRate+(1-lag)*motorHz*step;
        field=field+(fieldRate+rate)*(h/2); fieldRate=rate;
        [a,b]=rhs(M,v,th,w,torque);
        [aa,bb]=rhs(M,v+.5*h*a,th+.5*h*w,w+.5*h*b,torque);
        [aaa,bbb]=rhs(M,v+.5*h*aa,th+.5*h*(w+.5*h*b),w+.5*h*bb,torque);
        [aaaa,bbbb]=rhs(M,v+h*aaa,th+h*(w+.5*h*bb),w+h*bbb,torque);
        z=z+h*(v+h*(a+aa+aaa)/6);
        th=th+h*(w+h*(b+bb+bbb)/6);
        v=v+h*(a+2*aa+2*aaa+aaaa)/6;
        w=w+h*(b+2*bb+2*bbb+bbbb)/6; ax=a; al=b;
        % Freeze retired particles so an early fall cannot affect a later tick.
        th(~active)=theta0(~active); v(~active)=0; w(~active)=0; z(~active)=0;
    end
end
n=max(n,1);
% Failing early cannot earn a smaller integrated error. Seconds, degrees, ratios.
R=reshape(4*sqrt(sq./n)+1.5*over+lastOut/duration+motion./n/300+ ...
    jitter./n/delta+2*sat./n+4*lagSum./n+.5*min(1,travelPeak/c.travelSteps)+ ...
    25*risk+100*(~active)+50*(duration-tEnd)/duration,N,K);
delay=zeros(N,1);
if refine
    % Stronger drift penalty. Add the same +0.5 to -0.5 maneuver as check_v22.
    R=R+reshape(6*min(1,travelPeak/c.travelSteps).^2,N,K);
    delay=pso22_turn(X,c);
end
weight=8;if refine==2,weight=60;end
J=mean(R,2)+.5*max(R,[],2)+weight*min(delay,1); J(~isfinite(J))=1e6;
end
function [a,b]=rhs(M,v,th,w,T)
s=sin(th); c=cos(th); X=M(5)*c+M(6)*s; Z=M(6)*c-M(5)*s;
m12=M(4)*Z+M(2); br=M(11)*(v/M(13)-w);
u=M(4)*X.*w.^2-(M(8)*v+M(9)*tanh(v/M(10)))-br/M(13)+M(12)/M(13)*T;
q=M(4)*M(7)*X+br-M(12)*T;
detM=M(1)*M(3)-m12.^2;
a=(M(3)*u-m12.*q)./detM; b=(M(1)*q-m12.*u)./detM;
end
