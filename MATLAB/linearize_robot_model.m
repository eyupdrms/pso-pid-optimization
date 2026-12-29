function L = linearize_robot_model(p)
% Input is TOTAL motor-shaft torque [N m]; state deviations from equilibrium.
if nargin==0, p=robot_parameters(); end
[M,~,drive]=derive_robot_model(p);
r=p.r; b=p.bAxle;
V=[-p.bRoll-p.fRoll/p.vSmooth-b/r^2,b/r;b/r,-b];
K=[0;p.mBody*p.g*hypot(p.dx,p.height)];
L.A=zeros(4); L.A(1,2)=1; L.A(3,4)=1;
L.A([2 4],[2 4])=M\V; L.A([2 4],3)=M\K;
L.B=zeros(4,1); L.B([2 4])=M\drive;
L.C=eye(4); L.D=zeros(4,1);
L.poles=eig(L.A); L.controllability=rank([L.B,L.A*L.B,L.A^2*L.B,L.A^3*L.B]);
L.thetaEq=p.eq;
% Measurement linearization: dynamic accelerometer tilt and gyro, no encoder.
L.Cfull=L.C;
L.C=[0 0 1 0;0 0 0 1];
L.D=zeros(2,1);
L.C(1,:)=L.C(1,:)-(cos(p.eq)*L.A(2,:)+(cos(p.eq)*p.imuZ+sin(p.eq)*p.imuX)*L.A(4,:))/p.g;
L.D(1)=-(cos(p.eq)*L.B(2)+(cos(p.eq)*p.imuZ+sin(p.eq)*p.imuX)*L.B(4))/p.g;
L.observability=rank([L.C;L.C*L.A;L.C*L.A^2;L.C*L.A^3]);
end
