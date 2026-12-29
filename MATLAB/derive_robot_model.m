function [M, passive, drive] = derive_robot_model(p, state)
% M*[xdd;theta_dd] = passive + drive*sum(motor torques) + [force; moment].
if nargin<1, p=robot_parameters(); end
if nargin<2, state=[0;0;p.eq;0]; end
theta=state(3); rate=state(4); v=state(2);
X=p.dx*cos(theta)+p.height*sin(theta);
Z=p.height*cos(theta)-p.dx*sin(theta);
jr=p.JrL+p.JrR; G=p.gear; r=p.r;
M11=p.totalMass+(p.JwL+p.JwR+jr*G^2)/r^2;
M12=p.mBody*Z+jr*G*(1-G)/r;
M22=p.Iy+p.mBody*(p.dx^2+p.height^2)-jr+jr*(1-G)^2;
M=[M11 M12;M12 M22];
bearing=p.bAxle*(v/r-rate);
resistance=p.bRoll*v+p.fRoll*tanh(v/p.vSmooth);
passive=[p.mBody*X*rate^2-resistance-bearing/r; p.mBody*p.g*X+bearing];
drive=G*[1/r;-1];
end
