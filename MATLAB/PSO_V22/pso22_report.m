function summary=pso22_report()
% Same observation horizon for RMS up to the first stop of either controller.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);out=fullfile(root,'Results','PSO_V22');
folders={fullfile(out,'ilk_arama'),fullfile(out,'ikinci_arama'),out};
for j=1:3
    dest=folders{j};D=load(fullfile(dest,'comparison.mat'));
    assert(isequal(D.res.pso,D.G{2,2:6}) && all(D.G.maxF_Hz==1200) && all(D.G.maxA_Hz_s==3000));
    [D.delay,D.turn]=pso22_turn([D.res.pid;D.res.pso],v22_case());
    D.S.common_s=zeros(height(D.S),1);D.S.commonRMS_deg=zeros(height(D.S),1);
    for i=1:numel(D.names)
        idx=2*i-1:2*i; shared=min(D.S.active_s(idx));D.S.common_s(idx)=shared;
        for k=1:2
            T=D.runs{i,k}; ang=rad2deg(T.theta-T.reference);
            D.S.commonRMS_deg(idx(k))=sqrt(mean(ang(T.t<=shared+1e-8).^2));
            writetable(T,fullfile(dest,sprintf('%s_%s.csv',D.names{i},D.G.profile(k))));
        end
    end
    D.G.reversal_ms=1000*D.delay;
    save(fullfile(dest,'comparison.mat'),'-struct','D');
    writetable(D.S,fullfile(dest,'comparison.csv'));writetable(D.G,fullfile(dest,'gains.csv'));
    writetable(array2table(D.turn,'VariableNames',{'s','angle','PID','PSO'}),fullfile(dest,'reversal.csv'));
    z=D.S;ix=[2 4 6 8 10 12];
    rows(j)=struct('PSO',j,'seed',D.res.seed,'particles',D.res.n,'iterations',D.res.iters,...
        'training_s',D.res.duration,'Kp',D.res.pso(1),'Ki',D.res.pso(2),'Kd',D.res.pso(3),...
        'Icap',D.res.pso(4),'Dms',D.res.pso(5),'completed',sum(z.pass(ix)),...
        'long_s',z.active_s(10),'push_s',z.active_s(12),'reverse_ms',D.delay(2)*1000,...
        'rms1_deg',z.rms_deg(6),'last1_deg',z.last1_deg(6)); %#ok<AGROW>
end
summary=struct2table(rows);writetable(summary,fullfile(out,'all_runs.csv'));disp(summary)
end
