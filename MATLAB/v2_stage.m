function [y,next]=v2_stage(stage,c,t,mem,u)
p=c.p; next=mem;
switch stage
    case 'sensor'
        th=u(3); w=u(4); ax=u(5); alpha=u(6);
        fx=cos(th)*ax-sin(th)*p.g+p.imuZ*alpha-p.imuX*w^2;
        fz=sin(th)*ax+cos(th)*p.g-p.imuX*alpha-p.imuZ*w^2;
        i=1+round(t/c.Ts); noise=c.noise(:,i).*[c.sigmaA;c.sigmaA;c.sigmaG];
        % DLPF surrogate, previous sample visible to host for one sample.
        beta=exp(-c.Ts/c.sensorTau);
        next=beta*mem+(1-beta)*([fx;fz;w+c.bias]+noise);
        valid=(i-1<round(c.gap(1)/c.Ts) || i-1>=round(c.gap(2)/c.Ts));
        y=[mem;double(valid)];
    case 'health'
        age=t-mem(1);
        pauseTime=0.015;
        if isfield(c,'pauseTime'), pauseTime=c.pauseTime; end
        if mem(2)==3 || age>=0.100-1e-10
            code=3;
        elseif u(4)==1
            code=0; next(1)=t;
        elseif age>=pauseTime-1e-10
            code=2;
        else
            code=1;
        end
        next(2)=code; y=[code;age];
    case 'filter'
        code=u(5); dt=u(6);
        if code==0
            acc=atan2(-u(1),u(2)); normG=hypot(u(1),u(2))/p.g;
            prediction=mem(1)+u(3)*dt;
            if ~mem(4) || dt>0.05
                th=acc;
            elseif normG>0.85 && normG<1.15
                correction=wrapAngle(acc-prediction);
                if isfield(c,'innovation')
                    correction=max(-c.innovation,min(c.innovation,correction));
                end
                th=prediction+dt/(c.tau+dt)*correction;
            else
                th=prediction;
            end
            next=[wrapAngle(th);acc;u(3);1];
        elseif code==3 || (code==2 && ~isfield(c,'kv'))
            next(4)=0;
        end
        y=next(1:3);
    case 'controller'
        y=rad2deg([wrapAngle(u(1)-u(4));u(3)]);
    case 'limiter'
        code=u(3);
        if isfield(c,'iCap')
            % Model net commanded travel in pulses. The board counts actual STEP edges.
            travel=mem(7)+round(mem(2))*c.Ts;
            if mem(8) || code>=2 || abs(travel)>=c.travelSteps || abs(u(1)+c.trim)>=rad2deg(c.limit)
                y=zeros(7,1); next=[zeros(6,1);travel;1;y]; % latch until next run
            elseif code==1
                y=mem(end-6:end); next(7)=travel;
            else
                if isfield(c,'speed22') && c.speed22
                    [y,s]=speed_pid22(u(1),u(2),u(4),mem(1:6),c);
                else
                    [y,s]=speed_pid21(u(1),u(2),u(4),mem(1:6),c);
                end
                next=[s;travel;0;y];
            end
            return
        end
        if code==0
            if isfield(c,'speedPI')
                [y,state]=speed_pi(u(1),u(2),u(4),mem(1:7),c);
            elseif isfield(c,'kv')
                [y,state]=accel_pid(u(1),u(2),u(4),mem(1:4),c);
            else
                [y,state]=bench_pid(u(1),u(2),u(4),mem(1:2),c);
            end
            next=[state;y];
        elseif code==1
            y=mem(end-6:end);
        else
            next=zeros(size(mem)); y=zeros(7,1);
        end
    case 'step'
        % Logical forward on both wheels after direction mapping.
        y=round(u(5))*[1;1];
    case 'motor'
        % Commanded electrical field vs. actual rotor position. At zero STEP
        % the field holds its last position. Each driver has its own field.
        if c.ideal
            y=[c.testTorque/2;c.testTorque/2;0;0]; return
        end
        target=u(1:2)*2*pi/p.ppr;
        q=p.gear*(u(3)/p.r-u(5)+c.initialTheta);
        dq=p.gear*(u(4)/p.r-u(6));
        lag=exp(-c.h/p.driverLag);
        rate=lag*mem(3:4)+(1-lag)*target;
        field=mem(1:2); next=[field+(mem(3:4)+rate)*c.h/2;rate];
        discreteField=round(field*p.ppr/(2*pi))*2*pi/p.ppr;
        phase=p.electricalCycles*(discreteField-q);
        available=p.torque0/sqrt(1+(dq/p.omegaKnee)^2);
        raw=available*sin(phase)+p.motorDamp*(mem(3:4)-dq);
        torque=max(-available,min(available,raw));
        flags=double([any(abs(phase)>=pi/2);any(abs(raw)>=available)]);
        if isfield(c,'kv') || isfield(c,'speedPI') || isfield(c,'iCap')
            % Include intermediate mechanical steps in each control-tick flag.
            flags=max(flags,mem(5:6));
            next(5:6)=flags*double(mod(round(t/c.h),round(c.Ts/c.h))~=0);
        end
        y=[torque;flags];
    case 'plant'
        y=mem;
        if abs(mem(3)-c.zero)>=c.limit, return; end
        z=mem(1:4); h=c.h; T=sum(u(1:2)); F=u(5);
        a=derivative(z,p,T,F,0.35);
        b=derivative(z+0.5*h*a,p,T,F,0.35);
        d=derivative(z+0.5*h*b,p,T,F,0.35);
        e=derivative(z+h*d,p,T,F,0.35);
        next=[z+h*(a+2*b+2*d+e)/6;a(2);a(4)];
end
end

function dz=derivative(z,p,T,F,height)
[M,Q,d]=derive_robot_model(p,z);
acc=M\(Q+d*T+[F;F*height*cos(z(3))]);
dz=[z(2);acc(1);z(4);acc(2)];
end

function a=wrapAngle(a)
a=atan2(sin(a),cos(a));
end
