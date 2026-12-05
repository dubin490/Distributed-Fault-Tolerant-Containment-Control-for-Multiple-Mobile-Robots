function [sys,x0,str,ts] =controller_F4(t,x,u,flag)
% Independent Qian nominal controller for Follower4.
% All parameters and formulas are local to this file.
switch flag
    case 0
        [sys,x0,str,ts]=mdlInitializeSizes;
    case 3
        sys=mdlOutputs(t,x,u);
    case 1
        sys=mdlDerivatives(t,x,u);
    case {2,4,9}
        sys=[];
    otherwise
        error(['Unhandled flag = ',num2str(flag)]);
end
end

function [sys,x0,str,ts]=mdlInitializeSizes
sizes=simsizes;
sizes.NumContStates=3;
sizes.NumDiscStates=0;
sizes.NumOutputs=9;
sizes.NumInputs=11;
sizes.DirFeedthrough=1;
sizes.NumSampleTimes=1;
sys=simsizes(sizes);
% States: [xi; reference heading; reference angular velocity].
% Current initial planner acceleration is chi_1*chi_2*[4.35;-0.95].
% Update this heading if the topology or robot/leader initial positions change.
x0=[pi/2;atan2(-0.95,4.35);0];
str=[];
ts=[0 0];
end

function sys=mdlDerivatives(t,x,u)
[sys,~]=computeController(t,x,u);
end

function sys=mdlOutputs(t,x,u)
[~,sys]=computeController(t,x,u);
end

function [derivatives,outputs]=computeController(~,x,u)
% Parameters: tune this follower here, once for both callbacks.
kappa_1=2;
kappa_2=6;
mathfrakh=0.1;
epsilon_1=0.1;
epsilon_2=0.8;
heading_bandwidth=8; % rad/s; candidate reference-filter parameter, not kappa.
heading_damping=1; % Damping ratio near alignment at nonzero speed.
heading_speed_scale=0.05; % m/s; smooth low-speed regularization.
a_v=0.6;
a_w=0.3;
b_v=1.25;
b_w=1.16;
R=[a_v,0;0,a_w];
B=[b_v,b_v;b_w,-b_w];
assert(epsilon_1>0 && epsilon_2>0 && epsilon_2<pi/2, ...
    'Require epsilon_1>0 and 0<epsilon_2<pi/2.');

% Continuous state and inputs, in the original model's order.
xi=x(1);
u=u(:);
p=u(1:2);
theta=u(3);
eta=u(4:5);
omega=eta(2);
b_zeta=u(6:7);
d_b_zeta=u(8:9);
d_d_b_zeta=u(10:11);

% Reference construction added for this comparison; not a Qian control-law term.
% Follow this follower's planned velocity, not the leaders' common direction.
[theta_reference,d_theta_reference,d_d_theta_reference]= ...
    headingReference(x(2),x(3),d_b_zeta,heading_bandwidth,heading_damping,heading_speed_scale);

% Convert the forward-point reference to the auxiliary pose reference.
reference=[b_zeta-mathfrakh*[cos(theta_reference);sin(theta_reference)];theta_reference];
d_reference=[d_b_zeta-mathfrakh*d_theta_reference*[-sin(theta_reference);cos(theta_reference)];d_theta_reference];
d_d_reference=[d_d_b_zeta-mathfrakh*(d_d_theta_reference*[-sin(theta_reference);cos(theta_reference)] ...
    -d_theta_reference^2*[cos(theta_reference);sin(theta_reference)]);d_d_theta_reference];

% Transverse functions and analytic derivatives with respect to xi.
% Approved correction: g_2 uses sin(2*xi), not the printed sin(xi).
g=[epsilon_1*sin(xi);epsilon_1*epsilon_2*sin(2*xi)/4];
d_g=[epsilon_1*cos(xi);epsilon_1*epsilon_2*cos(2*xi)/2];
d_d_g=[-epsilon_1*sin(xi);-epsilon_1*epsilon_2*sin(2*xi)];
g_3=epsilon_2*cos(xi);
d_g_3=-epsilon_2*sin(xi);
d_d_g_3=-epsilon_2*cos(xi);
theta_bar=theta-g_3;
rotation=[cos(theta_bar),-sin(theta_bar);sin(theta_bar),cos(theta_bar)];
d_rotation=[-sin(theta_bar),-cos(theta_bar);cos(theta_bar),-sin(theta_bar)];
d_d_rotation=-rotation;
p_axle=p-mathfrakh*[cos(theta);sin(theta)];
q_bar=[p_axle+rotation*g;theta_bar];
J=[[cos(theta);sin(theta);0],[d_rotation*g;1]];
J_bar=[J,[-d_g_3*d_rotation*g+rotation*d_g;-d_g_3]];

% Virtual control and auxiliary-state derivative.
z_1=q_bar-reference;
virtual=J_bar\(-kappa_1*z_1+d_reference);
d_xi=virtual(3);
alpha_1=virtual(1:2);

% Analytic time derivative of the virtual control.
d_theta_bar=omega-d_g_3*d_xi;
d_J_bar=[[-sin(theta)*omega;cos(theta)*omega;0], ...
    [d_d_rotation*d_theta_bar*g+d_rotation*d_g*d_xi;0], ...
    [(-d_d_g_3*d_xi*d_rotation*g ...
    -d_g_3*(d_d_rotation*d_theta_bar*g+d_rotation*d_g*d_xi) ...
    +d_rotation*d_theta_bar*d_g+rotation*d_d_g*d_xi);-d_d_g_3*d_xi]];
d_q_bar=J*eta+J_bar(:,3)*d_xi;
d_z_1=d_q_bar-d_reference;
d_virtual=J_bar\(-kappa_1*d_z_1+d_d_reference-d_J_bar*virtual);
d_alpha_1=d_virtual(1:2);

% Known nominal dynamics: eta_dot=-R*eta+B*u. No fault compensation.
z_2=eta-alpha_1;
control=B\(R*eta+d_alpha_1-kappa_2*z_2-J.'*z_1);

% mdlDerivatives: Qian auxiliary state plus the two reference-filter states.
derivatives=[d_xi;d_theta_reference;d_d_theta_reference];

% mdlOutputs: preserve the existing 9-channel diagnostic interface.
outputs(1:2,1)=control;
outputs(3:4,1)=p-b_zeta; % Common physical tracking error, not q_bar error.
outputs(5,1)=xi;
outputs(6:7,1)=alpha_1;
outputs(8,1)=norm(z_1(1:2));
outputs(9,1)=det(J_bar);
end

function [theta_reference,d_theta_reference,d_d_theta_reference]=headingReference(theta_reference,d_theta_reference,d_b_zeta,heading_bandwidth,heading_damping,heading_speed_scale)
% Smooth direction alignment: no atan2 branch cut, division by zero, or jerk.
% The directional drive is speed-weighted sin(target heading - reference heading).
% At zero speed the directional drive vanishes and angular velocity is damped.
% This filter has lag; it does not guarantee exact direction tracking or no loops.
assert(heading_bandwidth>0 && heading_damping>0 && heading_speed_scale>0);
d_d_theta_reference=-2*heading_damping*heading_bandwidth*d_theta_reference ...
    +heading_bandwidth^2*(-sin(theta_reference)*d_b_zeta(1) ...
    +cos(theta_reference)*d_b_zeta(2))/sqrt(d_b_zeta.'*d_b_zeta+heading_speed_scale^2);
end
