function [sys,x0,str,ts] =controller_F2(t,x,u,flag)
% Independent Qian CMNN fault-compensating controller for Follower2.
% All parameters and formulas are local to this file.
x0=[]; str=[]; ts=[];
switch flag
    case 'configuration'
        sys=cmnnParameters();
    case 'diagnostics'
        [~,~,sys]=computeController(t,x,u);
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
network=cmnnParameters();
sizes.NumContStates=network.stateCount;
sizes.NumDiscStates=0;
sizes.NumOutputs=9;
sizes.NumInputs=11;
sizes.DirFeedthrough=1;
sizes.NumSampleTimes=1;
sys=simsizes(sizes);
% States: [xi; reference heading; reference angular velocity].
% Current initial planner acceleration is chi_1*chi_2*[-3.46;0.54].
% Update this heading if the topology or robot/leader initial positions change.
x0=[pi/2;atan2(0.54,-3.46);0];
x0=[x0;network.initialWeights(:);network.initialCenters(:);network.initialWidths(:)];
str=[];
ts=[0 0];
end

function sys=mdlDerivatives(t,x,u)
[sys,~]=computeController(t,x,u);
end

function sys=mdlOutputs(t,x,u)
[~,sys]=computeController(t,x,u);
end

function [derivatives,outputs,diagnostics]=computeController(t,x,u)
% Parameters: tune this follower here, once for both callbacks.
kappa_1=2;
kappa_2=6;
mathfrakh=0.1;
epsilon_1=0.1;
epsilon_2=0.8;
heading_bandwidth=4; % rad/s; candidate reference-filter parameter, not kappa.
heading_damping=1; % Damping ratio near alignment at nonzero speed.
heading_speed_scale=0.05; % m/s; smooth low-speed regularization.
a_v=0.9;
a_w=0.5;
b_v=1.2;
b_w=1.08;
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

% Known nominal dynamics, followed by the wheel-side CMNN compensation in TIE (44).
z_2=eta-alpha_1;
nominalControl=B\(R*eta+d_alpha_1-kappa_2*z_2-J.'*z_1);
if nargout>2
    [compensation,networkDerivative,networkDetails]=computeCMNN(t,x,nominalControl,z_2,B);
else
    [compensation,networkDerivative]=computeCMNN(t,x,nominalControl,z_2,B);
end
control=nominalControl-compensation;
diagnostics=[];
if nargout>2
    diagnostics=struct('nominalControl',nominalControl,'compensation',compensation, ...
        'control',control,'velocityError',z_2,'B',B,'network',networkDetails, ...
        'virtualVelocity',alpha_1,'virtualAcceleration',d_alpha_1);
end

% mdlDerivatives: [xi; heading; heading rate; CMNN weights; centers; widths].
derivatives=[d_xi;d_theta_reference;d_d_theta_reference;networkDerivative];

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


function network=cmnnParameters()
% Implementation choices, not numerical settings supplied by Qian TIE.
% Public metadata: controller_Fi([],[],[],'configuration'). No simulation.
network.inputCount=3;
network.nodeCount=7;
network.outputCount=2;
network.torqueInputScale=20; % F2: improve resolution of ordinary wheel commands.
network.inputEncoding='asinh';
network.featureDivisor=3; % Smooth, invertible compression; no clipping.
network.timeInputScale=50; % Intended first validation horizon: 0--50 s.
network.initialWeights=zeros(1,network.nodeCount,network.outputCount);
% F2 input-only design from the recorded 50 s run: five local nodes and
% two broad startup nodes. Selection/configuration: verification/F2_seven_nodes_20261016_221316.
% No true fault parameters or oracle-fitted weights enter this initialization.
network.initialCenters=repmat([-0.35656137264587989,-0.28689443516554192,-0.0130700680014948,0.17080206933621148,0.29125263111094946,-1.5286041784489197,1.5562132636901744; ...
    -0.69115524726169586,0.27880557688062868,0.013296409610344079,0.28214892604240621,-0.27567317477164782,1.6327257270404927,-1.6112849227766275; ...
    0.5,0.5,0.5,0.5,0.5,0.5,0.5],1,1,2);
network.initialWidths=repmat([0.61568217048685969,0.30512937789191086,0.26057246329540024,0.26057246329540024,0.33572915359186495,2.8317567458996225,2.6924029699383749; ...
    0.61568217048685969,0.30512937789191086,0.26057246329540024,0.26057246329540024,0.33572915359186495,2.8317567458996225,2.6924029699383749; ...
    1,1,1,1,1,1,1],1,1,2);
% Positive grouped gains extend the unit coefficients of TIE eq. (45).
network.learningRates=[30,1e-6,1e-6]; % Weight, center, width gradient coefficients.
network.leakageRates=[0.01,1e-4,1e-4]; % DIRECT leakage: gamma * bar_gamma.
network.minimumWidth=1e-4; % Diagnostic only. Never clips/projects a state.
network.weightIndices=4:17;
network.centerIndices=18:59;
network.widthIndices=60:101;
network.stateCount=101;
network.layoutVersion='qian-cmnn-3x7x2-v1';
network.configurationVersion='F2-asinh20-five-local-two-broad-20261016';
network.inputDescription='[asinh(nominal_right/20)/3; asinh(nominal_left/20)/3; t/50]';
end

function [compensation,networkDerivative,details]=computeCMNN(t,x,nominalControl,z_2,B)
% TIE (44)--(45), two wheel channels. No true fault parameters are used.
% The network input uses nominalControl, so compensation creates no new
% algebraic loop. This input choice is documented as an adaptation choice.
network=cmnnParameters();
assert(numel(x)==network.stateCount && all(isfinite(x)), ...
    'QianFTC:StateLayout','Expected 101 finite states; use this FTC model and controller together.');
hat_Theta=reshape(x(network.weightIndices),1,7,2);
hat_iota=reshape(x(network.centerIndices),3,7,2);
hat_zeta=reshape(x(network.widthIndices),3,7,2);
if any(hat_zeta<=network.minimumWidth,'all')
    error('QianFTC:WidthTooSmall', ...
        'CMNN width reached %.6g at t=%.9g s (diagnostic threshold %.6g). No projection or clipping was applied.', ...
        min(hat_zeta,[],'all'),t,network.minimumWidth);
end
networkInput=[asinh(nominalControl/network.torqueInputScale)/network.featureDivisor;t/network.timeInputScale];
assert(all(isfinite(networkInput)) && all(isfinite(z_2)), ...
    'QianFTC:NonfiniteInput','Network input or velocity tracking error is nonfinite.');
offset=reshape(networkInput,3,1,1)-hat_iota;
hat_Phi=exp(-sum((offset./hat_zeta).^2,1));
Phi_iota=2*offset./hat_zeta.^2.*hat_Phi;
Phi_zeta=2*offset.^2./hat_zeta.^3.*hat_Phi;
% Full matrix multiplication is required: B is generally not diagonal.
adaptationDrive=reshape(B.'*z_2,1,1,2);
d_hat_Theta=network.learningRates(1)*hat_Phi.*adaptationDrive ...
    -network.leakageRates(1)*hat_Theta;
d_hat_iota=network.learningRates(2)*Phi_iota.*hat_Theta.*adaptationDrive ...
    -network.leakageRates(2)*hat_iota;
d_hat_zeta=network.learningRates(3)*Phi_zeta.*hat_Theta.*adaptationDrive ...
    -network.leakageRates(3)*hat_zeta;
compensation=reshape(sum(hat_Theta.*hat_Phi,2),2,1);
networkDerivative=[d_hat_Theta(:);d_hat_iota(:);d_hat_zeta(:)];
assert(all(isfinite(networkDerivative)) && all(isfinite(compensation)), ...
    'QianFTC:NonfiniteNetwork','CMNN output or update is nonfinite. No fallback controller was substituted.');
details=[];
if nargout>2
    details=struct('input',networkInput,'basis',reshape(hat_Phi,7,2), ...
        'centerGradient',Phi_iota,'widthGradient',Phi_zeta, ...
        'drive',reshape(adaptationDrive,2,1),'weights',hat_Theta, ...
        'centers',hat_iota,'widths',hat_zeta,'parameters',network);
end
end
