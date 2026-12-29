function T=run_simulation(c,engine)
if nargin<1, c=pd_case(); end
% Named strings retain the original V1.6 interface. Use pd_case(name) for V2.
if ischar(c)||isstring(c), c=bench_case(c); end
if nargin<2, engine='matlab'; end
ratio=round(c.Ts/c.h); assert(ratio>=1 && abs(ratio*c.h-c.Ts)<1e-12);
if strcmpi(engine,'simulink')
    mdl='Self_Balancing_Robot_V2';
    load_system(fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']));
    in=Simulink.SimulationInput(mdl);
    in=in.setVariable('BC',c,'Workspace',mdl);
    in=in.setModelParameter('FixedStep',num2str(c.h,17),'StopTime',num2str(c.duration,17));
    out=sim(in); log=out.get('TickLog');
    rows=[log.time(:),log.signals.values];
else
    stages={'sensor','health','filter','controller','limiter','step','motor','plant'};
    mem=cell(1,8);
    for j=1:8, [~,~,mem{j}]=v2_spec(stages{j},c); end
    N=round(c.duration/c.h);
    rows=zeros(floor(N/ratio)+1,numel(v2_names())); n=0;
    for k=0:N
        t=k*c.h; z=mem{8}; ref=c.zero+deg2rad(c.trim);
        F=c.force*double(k>=round(0.4/c.h) && k<round(0.52/c.h));
        tick=mod(k,ratio)==0;
        if tick
            [imu,mem{1}]=v2_stage('sensor',c,t,mem{1},z);
            [health,mem{2}]=v2_stage('health',c,t,mem{2},imu);
            [estimate,mem{3}]=v2_stage('filter',c,t,mem{3},[imu;health]);
            feedback=v2_stage('controller',c,t,[],[estimate;ref]);
            [ctrl,mem{5}]=v2_stage('limiter',c,t,mem{5},[feedback;health]);
            hz=v2_stage('step',c,t,[],ctrl);
        end
        [motor,mem{7}]=v2_stage('motor',c,t,mem{7},[hz;z]);
        [~,mem{8}]=v2_stage('plant',c,t,z,[motor;F]);
        if tick
            n=n+1; rows(n,:)=[t;z;ref;imu;health;estimate;ctrl;hz;motor;F]';
            if abs(z(3)-c.zero)>=c.limit, break; end
        end
    end
    rows=rows(1:n,:);
end
last=find(abs(rows(:,4)-c.zero)>=c.limit,1);
if ~isempty(last), rows=rows(1:last,:); end
names=v2_names();
if isfield(c,'kv'), names{21}='accelHzPerS'; end
T=array2table(rows,'VariableNames',names);
end
