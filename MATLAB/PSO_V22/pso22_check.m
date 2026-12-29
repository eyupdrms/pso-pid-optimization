function [S,runs]=pso22_check(withSimulink,stage)
% Independent evaluation with the unmodified project solver and SLX.
if nargin==0,withSimulink=true;end
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
out=fullfile(root,'Results','PSO_V22');
if nargin>1 && stage==1,out=fullfile(out,'ilk_arama');end
if nargin>1 && stage==2,out=fullfile(out,'ikinci_arama');end
load(fullfile(out,'search.mat'),'res');
names={'small','half','arti1','eksi1','uzun','itme'};
labels={'0,2°','0,5°','+1°','−1°','+1°  /  20 s','8 N itme'};
types=["PID";"PSO"]; gains=[res.pid;res.pso]; runs=cell(numel(names),2);
n=0;errSL=nan(2,1);
for i=1:numel(names)
 for j=1:2
    c=pso22_case(names{i},gains(j,:));
    T=run_simulation(c); runs{i,j}=T;
    assert(all(isfinite(T{:,:}),'all') && all(abs(T.velHz)<=c.maxF+1e-5));
    if withSimulink && i==3
        A=run_simulation(c,'simulink');
        assert(isequal(size(T),size(A)));
        errSL(j)=max(abs(T{:,:}-A{:,:}),[],'all');
        fprintf('Simulink vs MATLAB %s max difference %.9g\n',types(j),errSL(j));
    end
    t=T.t; angle=rad2deg(T.theta-c.zero); absE=abs(angle);
    est=rad2deg(T.thetaHat-c.zero); travel=[0;cumsum(T.hzL(1:end-1))*c.Ts];
    trip=find(absE>=6 | abs(est)>=6 | abs(travel)>=c.travelSteps,1);
    if isempty(trip), trip=numel(t); end
    net=max(abs(travel)); risk=any(T.lossRisk>0); cause="Tamamlandı";
    if net>=c.travelSteps,cause="STEP sınırı";
    elseif max(absE)>=6 || max(abs(est))>=6,cause="Açı sınırı";
    elseif risk,cause="Faz riski";end
    ok=abs(t(end)-c.duration)<1e-8 && cause=="Tamamlandı";
    if ok,assert(max(abs(diff([0;T.velHz])))<=c.maxA*c.Ts+1e-6);end
    settled=NaN; outside=find(absE>.25,1,'last');
    if isempty(outside),outside=0;end
    if ok && outside<numel(t) && t(end)-t(outside+1)>=.5, settled=t(outside+1);end
    if c.initialDeg==0, over=max(absE); else, over=max(0,max(-sign(c.initialDeg)*angle));end
    n=n+1;
    rows(n)=struct('caseID',string(names{i}),'profile',types(j),'duration_s',c.duration,...
        'end_s',t(end),'active_s',t(trip),'result',cause,'pass',ok,'peak_deg',max(absE),...
        'rms_deg',sqrt(mean(angle.^2)),'last1_deg',max(absE(t>=t(end)-1)),...
        'settle_s',settled,'overshoot_deg',over,'maxHz',max(abs(T.velHz)),...
        'maxNetSteps',net,'ramp_pct',100*mean(T.satRamp),'speed_pct',100*mean(T.satSpeed),...
        'phaseRisk',risk,'reverseConflict_ms',1000*c.Ts*sum(abs(T.P+T.D)>=50 & (T.P+T.D).*T.velHz<0),...
        'maxX_mm',1000*max(abs(T.x))); %#ok<AGROW>
    fprintf('%s %s: %s %.3fs max=%.4f RMS=%.4f, net=%.2f, risk=%d\n', ...
        names{i},types(j),cause,t(trip),max(absE),rows(n).rms_deg,net,risk);
    writetable(T,fullfile(out,sprintf('%s_%s.csv',names{i},types(j))));
 end
end
S=struct2table(rows);
for k=1:numel(names)
    idx=2*k-1:2*k;shared=min(S.active_s(idx));S.common_s(idx)=shared;
    for j=1:2
        T=runs{k,j};ang=rad2deg(T.theta-T.reference);
        S.commonRMS_deg(idx(j))=sqrt(mean(ang(T.t<=shared+1e-8).^2));
    end
end
writetable(S,fullfile(out,'comparison.csv'));
G=array2table(gains,'VariableNames',{'Kp','Ki','Kd','Icap_Hz','Dfilter_ms'});
G=addvars(G,types,'Before',1,'NewVariableNames','profile');G.maxF_Hz=[1200;1200];G.maxA_Hz_s=[3000;3000];
G.cost=[res.baseCost;res.cost];G.simulinkDiff=errSL;
writetable(G,fullfile(out,'gains.csv'));
[delay,turn]=pso22_turn(gains,v22_case());
for j=1:2
    st=zeros(6,1); cfg=pso22_case('arti1',gains(j,:));
    for k=1:size(turn,1)
        gyro=-.5*pi/.2*sin(pi*max(0,min(1,(turn(k,1)-4)/.2)));
        [y,st]=speed_pid22(turn(k,2),gyro,cfg.Ts,st,cfg);
        assert(abs(y(5)-turn(k,j+2))<1e-6);
    end
end
writetable(array2table(turn,'VariableNames',{'s','angle','PID','PSO'}),fullfile(out,'reversal.csv'));
G.reversal_ms=1000*delay;writetable(G,fullfile(out,'gains.csv'));disp(delay)
save(fullfile(out,'comparison.mat'),'res','names','labels','S','G','runs','errSL','delay','turn');
end
