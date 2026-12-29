function [w,n,z,period]=v2_spec(stage,c)
period=c.Ts; z=[];
switch stage
    case 'sensor'
        w=6; n=4; z=[-c.p.g*sin(c.initialTheta);c.p.g*cos(c.initialTheta);c.bias];
    case 'health', w=4; n=2; z=[-c.Ts;0];
    case 'filter', w=[4 2]; n=3; z=[c.initialTheta;c.initialTheta;0;0];
    case 'controller', w=[3 1]; n=2;
    case 'limiter', w=[2 2]; n=7; z=zeros(9+2*isfield(c,'kv')+5*isfield(c,'speedPI')+6*isfield(c,'iCap'),1);
    case 'step', w=7; n=2;
    case 'motor', w=[2 6]; n=4; z=zeros(4+2*(isfield(c,'kv')||isfield(c,'speedPI')||isfield(c,'iCap')),1); period=c.h;
    case 'plant', w=[4 1]; n=6; z=c.x0; period=c.h;
    otherwise, error('Unknown stage %s',stage)
end
end
