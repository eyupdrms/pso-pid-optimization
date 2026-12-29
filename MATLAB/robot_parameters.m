function [p, ledger] = robot_parameters(rodMass)
% SI. Blank measured/CAD entries retain NaN in ledger; pilot values are explicit.
file = fullfile(fileparts(mfilename('fullpath')),'robot_parameters.csv');
ledger = readtable(file,'TextType','string','Encoding','UTF-8');
p = struct();
for k = 1:height(ledger)
    v = ledger.value_SI(k);
    if isnan(v), v = ledger.pilot_SI(k); end
    p.(ledger.key(k)) = v;
end
assert(all([p.mBody,p.r,p.Iy,p.height,p.gear,p.JwL,p.JwR] > 0));
p.inertiaCG=[p.IxxCG p.IxyCG p.IxzCG;p.IxyCG p.Iy p.IyzCG;p.IxzCG p.IyzCG p.IzzCG];
assert(abs(p.rodUpperZ-p.rodLowerZ-p.rodLength)<1e-9);
if nargin==0, rodMass=p.rodMassMeasured; end
if isfinite(rodMass)
    assert(rodMass>0);
    delta=4*(rodMass-p.rodMassScaled);
    center=[p.dx;p.dy;p.height];
    rodZ=(p.rodLowerZ+p.rodUpperZ)/2;
    shifted=(p.mBody*center+delta*[0;0;rodZ])/(p.mBody+delta);
    % Four vertical rods at (+/-75, +/-75) mm. Move all inertias via axle.
    parallel=@(x) dot(x,x)*eye(3)-x*x';
    transverse=p.rodLength^2/12+0.004^2/4+0.075^2+rodZ^2;
    rodTensor=diag([transverse transverse 2*0.075^2+0.004^2/2]);
    axle=p.inertiaCG+p.mBody*parallel(center)+delta*rodTensor;
    p.mBody=p.mBody+delta;
    p.inertiaCG=axle-p.mBody*parallel(shifted);
    p.dx=shifted(1); p.dy=shifted(2); p.height=shifted(3);
    p.IyAxle=axle(2,2); p.Iy=p.inertiaCG(2,2);
    p.IxxCG=p.inertiaCG(1,1); p.IzzCG=p.inertiaCG(3,3);
    p.IxyCG=p.inertiaCG(1,2); p.IxzCG=p.inertiaCG(1,3); p.IyzCG=p.inertiaCG(2,3);
    p.totalCorrected=p.totalCorrected+delta;
end
p.eq = -atan2(p.dx,p.height);
p.totalMass = p.mBody + p.mL + p.mR;
end
