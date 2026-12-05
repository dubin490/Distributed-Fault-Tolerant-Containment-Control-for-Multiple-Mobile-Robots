function [sys,x0,str,ts] =estimator_F4(t,x,u,flag)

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
end
%
%=============================================================================
% mdlInitializeSizes
% Return the sizes, initial conditions, and sample times for the S-function.
%=============================================================================
%
function [sys,x0,str,ts]=mdlInitializeSizes
sizes = simsizes;
sizes.NumContStates  = 4;
sizes.NumDiscStates  = 0;
sizes.NumOutputs     = 8;
sizes.NumInputs      = 8;
sizes.DirFeedthrough = 1;
sizes.NumSampleTimes = 1;
sys = simsizes(sizes);
%
x0 = [-3 0.5 -3 0.5];% Both planner positions match system_F4
str = [];
ts  = [0 0];
end
% end mdlInitializeSizes
%
%=============================================================================
% mdlDerivatives
% Return the derivatives for the continuous states.
%=============================================================================
%
function sys=mdlDerivatives(t,x,u)
[sys,~]=computeEstimator(t,x,u);
end

function sys=mdlOutputs(t,x,u)
[~,sys]=computeEstimator(t,x,u);
end

function [derivatives,outputs]=computeEstimator(t,x,u)
% Single source for parameters and calculations used by both callbacks.
%parameters
chi_1=9.38;%参考信号增益b_zeta
chi_2=3.5;%参考信号增益zeta
vartheta=0.9;
%states
b_zeta=x(1:2);
zeta=x(3:4);
%input
r_0=u(1:2);
r_1=u(3:4);
r_2=u(5:6);
r_3=u(7:8);
b_e=vartheta*(0.50*(r_0-r_1)+0.70*(r_0-r_2)+0.10*(r_0-r_3));
T_s=paper3_sampling_period();
sample_t=round(t/T_s)*T_s;
if sample_t>t+1e-10
    sample_t=sample_t-T_s;
end
% Keep the initial additive fault; retain 20 percent as the steady bias.
b_e=b_e+10*[0.04*(0.2+0.8*exp(-2*sample_t));0.03*(0.2+0.8*exp(-2*sample_t))];
%derivative
d_b_zeta=-chi_1*(b_zeta-zeta);
d_zeta=-chi_2*b_e;
d_d_b_zeta=-chi_1*(d_b_zeta-d_zeta);
%mdlDerivatives
derivatives(1:2)=d_b_zeta;
derivatives(3:4)=d_zeta;

% Recorded outputs (original order).
outputs(1:2)=b_zeta;
outputs(3:4)=d_b_zeta;
outputs(5:6)=d_d_b_zeta;
outputs(7:8)=zeta;
end

