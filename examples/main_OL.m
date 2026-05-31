%% Open-Loop Feed-Drive Response Study
clear
close all
repoRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repoRoot, 'src'));
% set(0,'defaulttextinterpreter','latex');
% set(0, 'DefaultLineLineWidth', 1.5);
% set(groot, 'DefaultLegendInterpreter', 'latex')
%% Open-loop test selection
% Options: 1 friction, 2 step, 3 ramp.
test_type = 1;
%% Simulation Parameters
T=0.0002; % sampling period
N=10000; % number of points
t=T*(0:(N-1)); % time vector
%% Plant Parameters
% A suffix of '1' denotes the x-axis; '2' denotes the y-axis
% Ball screw parameters
l1=45.5;      % Coulomb friction [N]
l2=54.80;
fs1=70;       % break-away friction (Stribeck model) [N]
fs2=70;
vs1=2.25e-3;  % Stribeck velocity [m/s]
vs2=2.25e-3;
encRes1 = 76.29*10e-9;  % encoder resolution

% Equivalent parameters for x-axis
Je1 = 88.08;            % inertia
Be1 = 467.2;            % damping
Ke1 = 124.76;           % motor torque constant

xAxisParams = struct('inertia',Je1,'damping',Be1,'torque',Ke1,'coulomb',...
    l1,'breakFriction',fs1,'stribeckVelocity',vs1);
% Equivalent parameters for y-axis
Je2 = 97.90;    % inertia
Be2 = 631.0;    % damping
Ke2 = 124.76;   % motor torque constant
yAxisParams = struct('inertia',Je2,'damping',Be2,'torque',Ke2,'coulomb',...
    l2,'breakFriction',fs2,'stribeckVelocity',vs2);  % organize params into struct

%% Initializations
% Plant initialization
x = zeros(1,N);
xDot = zeros(1,N);
xDDot = zeros(1,N);

x2 = zeros(1,N);
xDot2 = zeros(1,N);
xDDot2 = zeros(1,N);

x3 = zeros(1,N);
xDot3 = zeros(1,N);
xDDot3 = zeros(1,N);

% Control input
u = zeros(1,N);
u2 = zeros(1,N);
u3 = zeros(1,N);

%% Reference signal
if test_type == 1
    r = 50*t;
elseif test_type == 2
    r = 100*ones(1,N);
elseif test_type == 3
    r = 50*t;
end
%% Simulation
for i=2:N-1
    fcut = 0;

    % Input
    u(i) = r(i);
    u2(i) = r(i);
    u3(i) = r(i);

    % Plant
    [x(i+1),xDot(i+1),xDDot(i)] = plant(u(i),x(i),xDot(i),fcut,T,...
        xAxisParams,1);
    [x2(i+1),xDot2(i+1),xDDot2(i)] = plant(u2(i),x2(i),xDot2(i),fcut,T,...
        xAxisParams,2);
    [x3(i+1),xDot3(i+1),xDDot3(i)] = plant(u3(i),x3(i),xDot3(i),fcut,T,...
        xAxisParams,3);
end
t = t(1:end-1);
u = u(1:end-1);
u2 = u2(1:end-1);
u3 = u3(1:end-1);
x = x(1:end-1);
xDot = xDot(1:end-1);
x2 = x2(1:end-1);
xDot2 = xDot2(1:end-1);
x3 = x3(1:end-1);
xDot3 = xDot3(1:end-1);

if test_type == 1
    figure;
    plot(xDot*1000, u, 'k'); hold on;
    plot(xDot2*1000, u2,'b');
    plot(xDot3*1000, u3,'r--');
    xlabel('Velocity (mm/s)')
    ylabel('Force (N)');
    xlim([0 100])
    legend('Viscous','Coulomb','Stribeck','Orientation','horizontal','Location','northoutside')
%     exportgraphics(gcf,'friction_behaviour.pdf','ContentType','vector')
elseif test_type == 2
    figure;
    subplot(2,1,1)
    plot(t, x*1000,'k'); hold on;
    plot(t, x2*1000,'b');
    plot(t, x3*1000,'r--');
    legend('Viscous','Coulomb','Stribeck','Orientation','horizontal','Location','northoutside')
    ylabel('Position (mm)');
    
    subplot(2,1,2)
    plot(t, xDot*1000,'k'); hold on;
    plot(t, xDot2*1000,'b');
    plot(t, xDot3*1000,'r--');
    xlabel('Time (s)')
    ylabel('Velocity (mm/s)');
    legend('Viscous','Coulomb','Stribeck','Orientation','horizontal','Location','northoutside')
%     exportgraphics(gcf,'ol_step_velocity.pdf','ContentType','vector')
elseif test_type == 3
    figure;
    subplot(2,1,1)
    plot(t, x*1000,'k'); hold on;
    plot(t, x2*1000,'b');
    plot(t, x3*1000,'r--');
    ylabel('Position (mm)');
    legend('Viscous','Coulomb','Stribeck','Orientation','horizontal','Location','northoutside')
    
    subplot(2,1,2)
    plot(t, xDot*1000,'k'); hold on;
    plot(t, xDot2*1000,'b');
    plot(t, xDot3*1000,'r--');
    xlabel('Time (s)')
    ylabel('Velocity (mm/s)');
    legend('Viscous','Coulomb','Stribeck','Orientation','horizontal','Location','northoutside')
%     exportgraphics(gcf,'ol_ramp_velocity.pdf','ContentType','vector')
end



