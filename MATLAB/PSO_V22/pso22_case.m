function c=pso22_case(name,g)
% Create an offline V2.2 case. No writes to the device or default gains.
if nargin<1,name='arti1';end
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
if nargin<2
    data=load(fullfile(root,'Results','PSO_V22','search.mat'),'res');g=data.res.pso;
end
assert(numel(g)==5 && all(isfinite(g)) && all(g>=0) && all(g<=[2000 1000 100 300 100]));
c=v22_case(name);c.kp=g(1);c.ki=g(2);c.kd=g(3);c.iCap=g(4);c.dMs=g(5);
assert(c.maxF==1200 && c.maxA==3000 && c.travelSteps==320 && c.pMs==0 && c.iAssist==0);
end
