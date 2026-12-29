function file=build_simulink_model()
% Rebuild from source in this directory. BC lives in the model workspace.
base=fileparts(mfilename('fullpath')); addpath(base);
mdl='Self_Balancing_Robot_V2'; file=fullfile(base,[mdl '.slx']);
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl,'Dirty'),'off'),'Önce açık modeldeki değişiklikleri kaydet.');
    close_system(mdl,0);
end
load_system('simulink'); new_system(mdl);
ws=get_param(mdl,'ModelWorkspace'); assignin(ws,'BC',pd_case());
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','BC.h', ...
    'StopTime','BC.duration','EnableMultiTasking','off','ReturnWorkspaceOutputs','on', ...
    'SaveTime','off','SaveOutput','off','SignalLogging','off','ZoomFactor','FitSystem');
names={'Robot Parameters','Reference Generator','Balance Controller','Saturation and Rate Limiter', ...
    'Stepper Command','Motor and Driver Dynamics','Nonlinear Robot Dynamics', ...
    'IMU Sensor Model','Fault and Safety Management','Complementary Filter','Disturbance Generator','Data Logging'};
keys={'param','ref','controller','limiter','step','motor','plant','sensor','health','filter','force','log'};
xy=[35 70;265 70;495 70;725 70;955 70;955 255;725 255;35 455;265 455;495 455;495 255;955 455];
info={'BC • SI','Sıfır + ince ayar','Hata ° / gyro °/s','PD + Kv → Hz/s → Hz','Sol ve sağ STEP • Hz', ...
    'Faz hatası → tork','x, v, θ, ω • RK4','İvme ve jiroskop','Veri yaşı • 25 / 100 ms','Pitch kestirimi','Yatay kuvvet • N','TickLog • 200 Hz'};
inputs={{},{'zero'},{'estimate','reference'},{'feedback','health'},{'controller'},{'stepHz','state'}, ...
    {'torque','loadN'},{'state'},{'sensor'},{'sensor','health'},{}, ...
    {'state','reference','sensor','health','estimate','controller','stepHz','torque','loadN'}};
tags={'zero','reference','feedback','controller','stepHz','torque','state','sensor','health','estimate','loadN',''};
for i=1:numel(names)
    path=[mdl '/' names{i}]; key=keys{i}; ins=inputs{i};
    color='[0.76 0.88 0.98]';
    if ismember(i,[6 7 11]), color='[1 0.87 0.68]'; elseif ismember(i,[8 9 10]), color='[0.72 0.91 0.79]'; end
    add_block('built-in/Subsystem',path,'Position',[xy(i,:) xy(i,:)+[166 66]],'BackgroundColor',color);
    set_param(path,'AttributesFormatString',info{i});
    if ismember(i,[6 7 10 11]), set_param(path,'NamePlacement','alternate'); end
    for j=1:numel(ins)
        pt=[25 30+j*40 125 51+j*40];
        if i==12
            add_block('simulink/Signal Routing/From',[path '/' ins{j}],'GotoTag',['V2_' ins{j}],'Position',pt);
        else
            add_block('built-in/Inport',[path '/' ins{j}],'Port',num2str(j),'Position',pt);
        end
    end
    switch key
        case 'param'
            add_block('simulink/Sources/Constant',[path '/Zero rad'],'Value','BC.zero','Position',[45 65 160 95]);
            src='Zero rad/1';
        case 'ref'
            add_block('simulink/Math Operations/Bias',[path '/Trim rad'],'Bias','BC.trim*pi/180','Position',[180 65 315 95]);
            add_line(path,'zero/1','Trim rad/1'); src='Trim rad/1';
        case 'force'
            id={'Push','Release'}; time={'0.4','0.52'}; amp={'BC.force','-BC.force'};
            for j=1:2
                add_block('simulink/Sources/Step',[path '/' id{j}],'Time',time{j},'After',amp{j}, ...
                    'Before','0','SampleTime','BC.h','Position',[45 40*j 95 40*j+22]);
            end
            add_block('simulink/Math Operations/Sum',[path '/Force N'],'Inputs','++','Position',[200 52 225 91]);
            add_line(path,'Push/1','Force N/1'); add_line(path,'Release/1','Force N/2'); src='Force N/1';
        case 'log'
            add_block('simulink/Signal Routing/Mux',[path '/Channels'],'Inputs',num2str(numel(ins)),'Position',[220 60 226 405]);
            for j=1:numel(ins), add_line(path,[ins{j} '/1'],sprintf('Channels/%d',j)); end
            add_block('simulink/Discrete/Zero-Order Hold',[path '/Control ticks'],'SampleTime','BC.Ts','Position',[275 220 350 250]);
            add_block('simulink/Sinks/To Workspace',[path '/Log SI'],'VariableName','TickLog', ...
                'SaveFormat','Structure With Time','MaxDataPoints','inf','Position',[395 220 490 250]);
            add_line(path,'Channels/1','Control ticks/1'); add_line(path,'Control ticks/1','Log SI/1');continue
        otherwise
            add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[path '/Equations'], ...
                'FunctionName','robot_v2_sfun','Parameters',['''' key ''',BC'],'Position',[190 60 340 60+35*numel(ins)]);
            for j=1:numel(ins), add_line(path,[ins{j} '/1'],sprintf('Equations/%d',j),'autorouting','on'); end
            src='Equations/1';
    end
    add_block('built-in/Outport',[path '/output'],'Position',[455 75 495 95]);
    add_line(path,src,'output/1','autorouting','on');
    if ismember(tags{i},inputs{12})
        add_block('simulink/Signal Routing/Goto',[path '/Record'],'GotoTag',['V2_' tags{i}], ...
            'TagVisibility','global','Position',[420 145 565 170]);
        add_line(path,src,'Record/1','autorouting','on');
    end
end
set_param([mdl '/' names{6}],'Orientation','left');
set_param([mdl '/' names{7}],'Orientation','left');
for i=[2 3 4 5 6 7 8 9 10]
    for j=1:numel(inputs{i})
        idx=find(strcmp(tags,inputs{i}{j}));
        add_line(mdl,[names{idx} '/1'],sprintf('%s/%d',names{i},j),'autorouting','on');
    end
end
set_param(mdl,'SimulationCommand','update');
set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,file); close_system(mdl,0);
end
