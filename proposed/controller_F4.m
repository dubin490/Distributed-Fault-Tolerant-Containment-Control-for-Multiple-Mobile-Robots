function [sys,x0,str,ts] =controller_F4(t,x,u,flag)
% Independent controller for Follower4. Edit this file only to tune this robot.
% Tracking gains are shared by this file's output and derivative calculations.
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
end

%% end csfunc
%
%=============================================================================
% mdlInitializeSizes
% Return the sizes, initial conditions, and sample times for the S-function.
%=============================================================================
%
function [sys,x0,str,ts]=mdlInitializeSizes

sizes = simsizes;
sizes.NumContStates  = 7;
sizes.NumDiscStates  = 0;
sizes.NumOutputs     = 9;
sizes.NumInputs      = 11;
sizes.DirFeedthrough = 1;
sizes.NumSampleTimes = 1;

sys = simsizes(sizes);

% Initial state order: a_v, a_w, c, rho_1, rho_4, m_2, m_3.
% Nominal initial estimates, matching Follower1; adaptation is enabled below.
x0 = [0; 0; 0; 1; 1; 1; 1];
str = [];
ts  = [0 0];
end
% end mdlInitializeSizes
%
%=============================================================================
% mdlDerivatives
% Return the derivatives for the continuous states.
%=============================================================================
%%
function sys=mdlDerivatives(t,x,u)
[sys,~]=computeController(t,x,u);
end

function sys=mdlOutputs(t,x,u)
[~,sys]=computeController(t,x,u);
end

function [derivatives,outputs]=computeController(t,x,u)
% Single source for parameters and calculations used by both callbacks.
kappa_1=25;
kappa_2=15;
% parameters
mathfrakh=0.1;%
%control gain
%adpative gains
gamma_av=0.5;
gamma_aw=0.5;
gamma_c=0.5;
gamma_rho1=1;
gamma_rho4=1;
gamma_m2=0.5;
gamma_m3=0.5;
b_gamma_av=0.02+(0.1-0.02)*exp(-0.15*t);
b_gamma_aw=0.02+(0.1-0.02)*exp(-0.15*t);
b_gamma_c=0.02+(0.1-0.02)*exp(-0.15*t);
b_gamma_rho1=0.02+(0.1-0.02)*exp(-0.15*t);
b_gamma_rho4=0.02+(0.1-0.02)*exp(-0.15*t);
% These two leakage gains increase exponentially from 0.02 to 0.1.
b_gamma_m2_initial=0.02;
b_gamma_m3_initial=0.02;
b_gamma_m2_final=0.1;
b_gamma_m3_final=0.1;
leakage_rate_m2=0.15; % 1/s; time constant is the reciprocal of this rate.
leakage_rate_m3=0.15;
b_gamma_m2=b_gamma_m2_initial+...
    (b_gamma_m2_final-b_gamma_m2_initial)*(1-exp(-leakage_rate_m2*t));
b_gamma_m3=b_gamma_m3_initial+...
    (b_gamma_m3_final-b_gamma_m3_initial)*(1-exp(-leakage_rate_m3*t));
% Nominal leakage centers, chosen independently of the unknown true values.
% Initial estimates remain the true values; leakage centers retain F1 nominal values.
a_v0=0;
a_w0=0;
c0=0;
rho_10=1;
rho_40=1;
m_20=1;
m_30=1;
%states
%adptive laws
h_a_v=x(1);
h_a_w=x(2);
h_c=x(3);
h_rho_1=x(4);
h_rho_4=x(5);
h_m_2=x(6);
h_m_3=x(7);
%input
p =u(1:2);
% p_1=p(1);
% p_2=p(2);
theta =u(3);
eta =u(4:5);
v=eta(1);
w=eta(2);
b_zeta =u(6:7);
d_b_zeta =u(8:9);
d_d_b_zeta =u(10:11);
%backstepping error
z_1=p-b_zeta;
J=[cos(theta), -mathfrakh*sin(theta);sin(theta), mathfrakh*cos(theta)];
% d_J=[-sin(theta), -1*mathfrakh*cos(theta);cos(theta), -1*mathfrakh*sin(theta)];
J_inv=[cos(theta), sin(theta);-(sin(theta)/mathfrakh), cos(theta)/mathfrakh];%逆矩阵
d_J_inv=[-sin(theta), cos(theta);-(cos(theta)/mathfrakh), -sin(theta)/mathfrakh];%逆的导
% d_d_b_zeta=-chi_1*(d_b_zeta-d_zeta);
d_p=J*eta;
d_theta=w;
%alpha1
alpha_1=J_inv*(d_b_zeta-kappa_1*z_1);
%d_alpha1
d_alpha_1_d_d_b_zeta =J_inv;
d_alpha_1_d_theta =d_J_inv*(d_b_zeta-kappa_1*z_1);
d_alpha_1_d_p =-kappa_1*J_inv;
d_alpha_1_d_b_zeta=kappa_1*J_inv;
d_alpha_1=d_alpha_1_d_d_b_zeta*d_d_b_zeta+d_alpha_1_d_theta*d_theta...
        +d_alpha_1_d_p*d_p+d_alpha_1_d_b_zeta*d_b_zeta;
%backstepping error
z_2=eta-alpha_1;
z_21=z_2(1);
z_22=z_2(2);
h_R=[h_a_v,0;0,h_a_w];
h_f=[h_c*sin(theta);0];
%alpha2
alpha_2=h_R*eta-h_f+d_alpha_1-kappa_2*z_2-J'*z_1;
alpha_21=alpha_2(1);
alpha_22=alpha_2(2);
%controler
f_1=h_m_3*h_rho_1;
f_2=h_m_2*h_rho_4;
g_1=alpha_21;
g_2=alpha_22;
o_u_r=(g_1+f_2*g_2)/(1+f_1*f_2);
o_u_l=(f_1*g_1-g_2)/(1+f_1*f_2);
b_u_r=h_rho_1*o_u_r;
b_u_l=h_rho_4*o_u_l;
% adpative laws
d_h_a_v=gamma_av*(-z_21*v-b_gamma_av*(h_a_v-a_v0));
d_h_a_w=gamma_aw*(-z_22*w-b_gamma_aw*(h_a_w-a_w0));
d_h_c=gamma_c*(z_21*sin(theta)-b_gamma_c*(h_c-c0));
%adptive laws
d_h_rho_1=user_Proj(h_rho_1,gamma_rho1*(-z_21*o_u_r-b_gamma_rho1*(h_rho_1-rho_10)));
d_h_rho_4=user_Proj(h_rho_4,gamma_rho4*(z_22*o_u_l-b_gamma_rho4*(h_rho_4-rho_40)));
d_h_m_2=user_Proj(h_m_2,gamma_m2*(z_21*b_u_l-b_gamma_m2*(h_m_2-m_20)));
d_h_m_3=user_Proj(h_m_3,gamma_m3*(z_22*b_u_r-b_gamma_m3*(h_m_3-m_30)));
% mdlDerivatives
derivatives(1)=d_h_a_v;
derivatives(2)=d_h_a_w;
derivatives(3)=d_h_c;
derivatives(4)=d_h_rho_1;
derivatives(5)=d_h_rho_4;
derivatives(6)=d_h_m_2;
derivatives(7)=d_h_m_3;

% Recorded outputs (original order).
outputs(1)=b_u_r;
outputs(2)=b_u_l;
outputs(3)=z_1(1);
outputs(4)=z_1(2);
outputs(5)=h_c;
outputs(6)=h_rho_1;
outputs(7)=h_rho_4;
outputs(8)=h_m_2;
outputs(9)=h_m_3;
end

function var=user_Proj(x,y)
if (x<=0.01&&y<0)
    var=0;
else
    var=y;
end
end
