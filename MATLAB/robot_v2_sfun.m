function robot_v2_sfun(b)
% Simulink Level-2 MATLAB S-function. Reuses the same pure stages as MATLAB.
b.NumDialogPrms=2;
stage=b.DialogPrm(1).Data; c=b.DialogPrm(2).Data;
[w,ny,~,period]=v2_spec(stage,c);
b.NumInputPorts=numel(w); b.NumOutputPorts=1;
for j=1:numel(w)
    b.InputPort(j).Dimensions=w(j);
    b.InputPort(j).DirectFeedthrough=~strcmp(stage,'plant');
    b.InputPort(j).SamplingMode='Sample';
end
b.OutputPort(1).Dimensions=ny; b.OutputPort(1).SamplingMode='Sample';
b.SampleTimes=[period 0]; b.SimStateCompliance='DefaultSimState';
b.RegBlockMethod('PostPropagationSetup',@storage);
b.RegBlockMethod('InitializeConditions',@reset);
b.RegBlockMethod('Outputs',@outputs);
b.RegBlockMethod('Update',@update);
end
function storage(b)
[~,~,z]=v2_spec(b.DialogPrm(1).Data,b.DialogPrm(2).Data);
b.NumDworks=1;
b.Dwork(1).Name='memory'; b.Dwork(1).Dimensions=max(1,numel(z));
b.Dwork(1).DatatypeID=0; b.Dwork(1).Complexity='Real'; b.Dwork(1).UsedAsDiscState=true;
end
function reset(b)
[~,~,z]=v2_spec(b.DialogPrm(1).Data,b.DialogPrm(2).Data);
if isempty(z), z=0; end
b.Dwork(1).Data=z;
end
function [s,c,m,u]=inputs(b)
s=b.DialogPrm(1).Data; c=b.DialogPrm(2).Data; m=b.Dwork(1).Data;

v=cell(b.NumInputPorts,1);
for j=1:numel(v), v{j}=b.InputPort(j).Data(:); end
u=vertcat(v{:});
end
function outputs(b)
if strcmp(b.DialogPrm(1).Data,'plant')
    b.OutputPort(1).Data=b.Dwork(1).Data; return
end
[s,c,m,u]=inputs(b);
b.OutputPort(1).Data=v2_stage(s,c,b.CurrentTime,m,u);
end
function update(b)
[s,c,m,u]=inputs(b);
[~,n]=v2_stage(s,c,b.CurrentTime,m,u);
if ~isempty(n), b.Dwork(1).Data=n; end
end
