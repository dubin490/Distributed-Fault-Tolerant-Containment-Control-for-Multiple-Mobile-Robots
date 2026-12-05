function [sys,x0,str,ts] =system_F4(t,x,u,flag)
% global tmp3;

switch flag,
  case 0,
    [sys,x0,str,ts]=mdlInitializeSizes;
  case 3,
   sys=mdlOutputs(t,x,u);
  case 1,
    sys=mdlDerivatives(t,x,u);
case {2,4,9},
     sys = [];
  otherwise
    error(['Unhandled flag = ',num2str(flag)]);
end
% end csfunc
%=============================================================================
% mdlInitializeSizes
% Return the sizes, initial conditions, and sample times for the S-function.
%=============================================================================
%
function [sys,x0,str,ts]=mdlInitializeSizes
sizes = simsizes;
sizes.NumContStates  = 5;
sizes.NumDiscStates  = 0;
sizes.NumOutputs     = 5;
sizes.NumInputs      = 2;
sizes.DirFeedthrough = 0; % Outputs depend only on continuous states.
sizes.NumSampleTimes = 1;
sys = simsizes(sizes);
x0 = [-3 0.5 -0.31747707613829279 0 0];% Outside hull; at rest; heading follows initial planner acceleration
str = [];
ts  = [0 0];

% end mdlInitializeSizes
%
%=============================================================================
% mdlDerivatives
% Return the derivatives for the continuous states.
%=============================================================================
%
function sys=mdlDerivatives(t,x,u)
%parameters
mathfrakh=0.1;%
a_v=0.6;
a_w=0.3;
b_v=1.25;
b_w=1.16;
c=0.1; % Common slope disturbance; matched to the paper3 plant.
varrho_r=0.9; % Actuator fault; matched to the formal experiment.
varrho_l=0.8; % Actuator fault; matched to the formal experiment.
additive_fault_scale=20; % Actuator fault; matched to the formal experiment.
%states
p=x(1:2);
p_1=p(1);
p_2=p(2);
theta=x(3);
eta=x(4:5);
v=eta(1);
w=eta(2);
%input
b_u_r=u(1);
b_u_l=u(2);
%the derivative of states
J=[cos(theta), -mathfrakh*sin(theta);sin(theta), mathfrakh*cos(theta)];
R=[a_v,0;0,a_w];
B=[b_v,b_v;
    b_w,-b_w];
D=[varrho_r,0;
    0,varrho_l];
%v=eta(1);
w=eta(2);
b_u=[b_u_r;b_u_l];
d_p=J*eta;
d_theta=w;
d_eta=-R*eta+B*D*b_u+[(c*sin(theta));0]+additive_fault_scale*[0.45+0.4*sin(1.2*t+pi/4);0.55+0.15*cos(0.9*t+pi/6)];
% mdlDerivatives
sys(1:2)=d_p;
sys(3)=d_theta;
sys(4:5)=d_eta;
% end mdlDerivatives
function sys=mdlOutputs(t,x,u)
%parameters
%states
p=x(1:2);
theta=x(3);
eta=x(4:5);
%mdlOutputs
sys(1:2)=p;
sys(3)=theta;
sys(4:5)=eta;
%end mdlOutputs

