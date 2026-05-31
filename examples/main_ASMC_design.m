%% Adaptive Sliding Mode Controller Design Study
clear
close all
repoRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repoRoot, 'src'));
%% Simulation Parameters
T=0.0002; % sampling period
% N=1000; % number of points
% t=T*(0:(N-1)); % time vector
%% Plant Model Parameters
% A suffix of '1' denotes the x-axis; '2' denotes the y-axis
% Ball screw parameters
% m1=;  % mass [kg]
% m2=;
% c1=;  % viscous damping coefficient [Ns/m]
% c2=;
l1=45.5;  % Coulomb friction [N]
% l2=;
fs1=100;  % break-away friction (Stribeck model) [N]
% fs2=;
vs1=2.25e-3;  % Stribeck velocity [m/s]
% vs2=;
p1=0.02;  % ball screw lead [m]
% p2=;
% % Motor parameters
% n1=;  % inertia
% n2=;
% h1=;  % viscous damping coefficient
% h2=;
% kt1=;  % torque constant
% kt2=;
% Equivalent parameters
% Je1 = (4*pi^2*n1 + m1*p1^2)/p1^2;  % inertia
% Je2 = (4*pi^2*n2 + m2*p2^2)/p2^2;
% Be1 = (4*pi^2*h1 + c1*p1^2)/p1^2;  % damping
% Be2 = (4*pi^2*h2 + c2*p2^2)/p2^2;
% Ke1 = 2*pi*kt1/p1;  % motor torque constant
% Ke2 = 2*pi*kt2/p2;


Je1 = 88.08;  % inertia
Be1 = 467.2;  % damping
Ke1 = 124.76;  % motor torque constant

xAxisParams = struct('inertia',Je1,'damping',Be1,'torque',Ke1,'coulomb',l1,...
    'breakFriction',fs1,'stribeckVelocity',vs1);  % organize params into struct

%% Reference Model
% X-axis
% Continuous-time matrices
A1 = [0 1; 0 -Be1/Je1];
B1 = [0; 1/Je1];
C1 = [1 0; 0 0];
D1 = 0;

refModel1 = ss(A1,B1,C1,D1);
Gz1 = c2d(refModel1,T);

Phi1 = Gz1.A;
Gamma1 = Gz1.B;

%% Trajectory Generation

feedrate = 0.05;  % feedrate [m/s]

% Circular trajectory
radius = 0.05;   % radius of circular trajectory [m]

[xCirc, xCircDot, xCircDDot] = circleRef(radius,feedrate,T,0);
[yCirc, yCircDot, yCircDDot] = circleRef(radius,feedrate,T,1);

% Sharp corner trajectory
x0 = 0.025; % starting point for sharp corner trajectory [m]
d = 0.05;   % distance covered in sharp corner trajectory [m]

[xSharp,xSharpDot,xSharpDDot,ySharp,ySharpDot,ySharpDDot]=sharpRef(x0,d,feedrate,T);

%% Controller Initialization
% P-PI
Kpp=28;
Kvp=66.5;
Kvi=0;

% ASMC
lambda1 = 510;  % sliding surface linear parameter
kBar1 = 500;    % variation rate for phi1 (nonlinear function of error)
k1 = 1000;      % static SMC gain
kHat1 = k1;     % adaptive SMC gain
Beta1 = 5;      % final damping ratio
gamma1 = 1.5;   % assists to adjust damping ratio
eMax1 = 0.001;  % maximum saturated error
epsilon1 = 0.1;
omegaBar1 = 1;
zeta1 = 0.00001;
xi1 = 10;

alpha1 = 10;
rho1 = 3;
delta1 = 0.1;

asmcParams = struct('lambda',lambda1,'kBar',kBar1,'kHat',kHat1,'Beta',Beta1,...
    'gamma',gamma1,'eMax',eMax1,'epsilon',epsilon1,'zeta',zeta1,'xi',xi1);

uncertParams = struct('alpha',alpha1,'rho',rho1,'delta',delta1);


%% Simulations
% Step reference
% r = 0.1*ones(1,N);
% rDot = zeros(1,N);
% rDDot = zeros(1,N);

% Circular reference
% r = xCirc;
% rDot = xCircDot;
% rDDot = xCircDDot;

% Sharp corner reference
r = xSharp;
rDot = xSharpDot;
rDDot = xSharpDDot;

% Number of points depends on length of reference
N = length(r);
t=T*(0:(N-1)); % time vector

% Plant initialization
x = zeros(1,N);
xDot = zeros(1,N);
xDDot = zeros(1,N);

% Reference model initialization
xRef = zeros(2,N);  % x-axis states
zxRef = zeros(1,N); % x-axis position measurement
yRef = zeros(2,N);  % y-axis states
zyRef = zeros(1,N); % y-axis position measurement

if isequal(r,xCirc)  % Initial conditions
    x(1) = xCirc(1);
    xDot(1) = xCircDot(1);
    xDDot(1) = xCircDDot(1);

    xRef(1,1) = xCirc(1);
    xRef(2,1) = xCircDot(1);
elseif isequal(r,xSharp)
    x(1) = xSharp(1);
    xDot(1) = xSharpDot(1);
    xDDot(1) = xSharpDDot(1);

    xRef(1,1) = xSharp(1);
    xRef(2,1) = xSharpDot(1);
end

% Uncertainty compensator
z = zeros(1,N);
zDot = zeros(1,N);
mu = zeros(1,N);
nu = zeros(1,N);

% Measurement noise
v = normrnd(0,5e-8,[1,N]);

% Controller signals
uBar1 = zeros(1,N);
u = zeros(1,N);

% Error signals
e1 = zeros(1,N);
eDot1 = zeros(1,N);


for i=1:N-1
    % Errors
    e1(i) = r(i) - x(i);
    eDot1(i) = rDot(i) - xDot(i);

    % ASMC
    [uBar1(i),kHat1] = asmc(e1(i),eDot1(i),xDot(i),rDDot(i),kHat1,T,asmcParams,xAxisParams);

    % Uncertainty compensation
    z(i) = x(i) - xRef(1,i);
    zDot(i) = xDot(i) - xRef(2,i);
    
    [nu(i),mu(i)] = uncert(z(i),zDot(i),mu(i),T,uncertParams);
    
    % control output signal
    u(i) = uBar1(i) + nu(i);
    
    % Actuator saturation
    if abs(u(i)) > 20*Ke1
        u(i) = 20*Ke1*sign(u(i));
    end

    % Reference Model
    xRef(:,i+1) = Phi1*xRef(:,i) + Gamma1*uBar1(i);
    zxRef(:,i+1) = xRef(1,i+1);

    % Plant
    [x(i+1),xDot(i+1),xDDot(i)] = plant(u(i),x(i),xDot(i),0,T,xAxisParams,3);
    x(i+1) = x(i+1) + v(i+1);  % adding measurement noise
end

%% Figures
figure;
plot(t,x);
xlabel('Time (s)');
ylabel('Position (m)');
title('Plant Position');

figure;
plot(t,xDot);
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Plant Velocity');

figure;
plot(t,xRef(1,:));
xlabel('Time (s)');
ylabel('Position (m)');
title('Reference Model Position');

figure;
plot(t,xRef(2,:));
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Reference Model Velocity');

