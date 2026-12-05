function [sys,x0,str,ts] =leader(t,x,u,flag)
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
sizes.NumContStates  = 0;
sizes.NumDiscStates  = 0;
sizes.NumOutputs     = 16;
sizes.NumInputs      = 0;
sizes.DirFeedthrough = 1;
sizes.NumSampleTimes = 1;
sys = simsizes(sizes);
x0  =[];%states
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
%states
%input
%the derivative of states
% mdlDerivatives
% end mdlDerivatives
function sys=mdlOutputs(t,x,u)
% % 定义矩阵 L1
% L_1 = [1,    0,    0,    0;
%      -0.8,  1.8, -0.4,   0;
%       0,    0,    0.9, -0.5;
%       0,    0,   -0.3,  1.3];
% % 定义矩阵 L2
% L_2 = [-0.7,  0,  -0.3, 0;
%       0,   -0.6,  0,    0;
%       0,    0,   -0.4,  0;
%       0,  -0.3,  -0.7,  0];

% 定义矩阵 L1
L_1 = [1,    0,    0,    0;
     -0.68, 1.8, -0.20, 0;
      0,    0,    0.9, -0.55;
      0,    0,   -0.10, 1.3];
% 定义矩阵 L2
L_2 = [-0.7,  0,    -0.3   0;
      0,   -0.92, 0,    0;
      0,    0,   -0.35, 0;
      0,  -0.70,   0,   -0.50];

v_leader = 0.4;

p_1=[v_leader*t; 2+0.8*sin(0.4*t)];
p_2=[2+v_leader*t; 0.8*sin(0.4*t)];
p_3=[v_leader*t; -2+0.8*sin(0.4*t)];
p_4=[-2+v_leader*t; 0.8*sin(0.4*t)];

p=[p_1;p_2;p_3;p_4];

varpi = -kron((L_1 \ L_2),eye(2, 2))*p;
varpi_1=varpi(1:2);
varpi_2=varpi(3:4);
varpi_3=varpi(5:6);
varpi_4=varpi(7:8);

%mdlOutputs
sys(1:2)=p_1;
sys(3:4)=p_2;
sys(5:6)=p_3;
sys(7:8)=p_4;
sys(9:10)=varpi_1;
sys(11:12)=varpi_2;
sys(13:14)=varpi_3;
sys(15:16)=varpi_4;
%end mdlOutputs

