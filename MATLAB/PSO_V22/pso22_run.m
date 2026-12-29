function res=pso22_run(seed,refine)
% Toolbox-free particle swarm in normalized coordinates. Deterministic seed.
if nargin<2,refine=2;end
if nargin==0,seed=2217+refine;end
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
out=fullfile(root,'Results','PSO_V22');if ~refine,out=fullfile(out,'ilk_arama');elseif refine==1,out=fullfile(out,'ikinci_arama');end
if ~isfolder(out),mkdir(out);end
state=rng; restore=onCleanup(@()rng(state)); rng(seed,'twister');
c=v22_case(); base=[c.kp c.ki c.kd c.iCap c.dMs];
lo=[20 0 0 0 0]; hi=[360 1000 25 300 100]; resolution=[1 1 .1 1 1];
N=64; iters=28; starts=[.2 .5 1]; duration=5;
% Include original gains and distribute initial derivative gains near zero too.
if refine
    lo=[5 0 0 0 0];N=80;iters=32;duration=12;
    if refine==2,N=112;iters=32;duration=20;end
end
x=rand(N,5); x(:,3)=x(:,3).^2;
x(1:5,:)=([base;180 850 2 120 20;100 500 0 80 0;135 850 1 80 12;80 80 5 60 5]-lo)./(hi-lo);
if refine
    x(6,:) = ([20 734 .2 276 96]-lo)./(hi-lo);
    x(7:24,1)=.14*x(7:24,1);x(7:24,2)=.48+.5*x(7:24,2);x(7:24,3)=.04*x(7:24,3);
    if refine==2
        x(25,:) = ([6 777 2 223 97]-lo)./(hi-lo);
        x(26:62,1)=.09*x(26:62,1);x(26:62,2)=.53+.46*x(26:62,2);
        x(26:62,3)=.12*x(26:62,3);x(26:62,4)=.18+.48*x(26:62,4);
    end
end
v=.1*(rand(N,5)-.5); best=inf(N,1); personal=x; globalBest=inf;
history=zeros(iters,8); timer=tic;
for k=1:iters
    X=round((lo+x.*(hi-lo))./resolution).*resolution;
    [cost,byCase]=pso22_cost(X,c,starts,duration,refine);
    if k==1,original=cost(1);originalCases=byCase(1,:);end
    ok=cost<best;best(ok)=cost(ok);personal(ok,:)=x(ok,:);
    [val,idx]=min(best);
    if val<globalBest
        globalBest=val; leader=personal(idx,:); candidate=X(idx,:); bestCases=byCase(idx,:);
    end
    history(k,:)=[k globalBest median(cost) candidate];
    fprintf('%2d/%d J=%9.4f   %g %g %.1f %g %g  [%.2f %.2f %.2f]  %.1fs\n', ...
        k,iters,globalBest,candidate,bestCases,toc(timer));
    writetable(array2table(history(1:k,:),'VariableNames', ...
        {'iter','best','median','Kp','Ki','Kd','Icap','Dms'}),fullfile(out,'history.csv'));
    inertia=.85-.45*(k-1)/(iters-1);
    v=inertia*v+1.55*rand(N,5).*(personal-x)+1.65*rand(N,5).*(leader-x);
    v=max(-.22,min(.22,v)); x=x+v;
    hit=x<0|x>1;v(hit)=-.4*v(hit);x=max(0,min(1,x));
end
res=struct('refine',refine,'pid',base,'pso',candidate,'seed',seed,'n',N,'iters',iters,'starts',starts, ...
    'duration',duration,'history',history,'lo',lo,'hi',hi,'resolution',resolution, ...
    'baseCost',original,'cost',globalBest,'originalCases',originalCases,'bestCases',bestCases, ...
    'maxF',c.maxF,'maxA',c.maxA,'elapsed',toc(timer));
save(fullfile(out,'search.mat'),'res');
disp(res)
end
