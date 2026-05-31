clear;
close all;
repoRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repoRoot, 'src'));
%% Trajectory Generation (reference signals)
T = 0.0002;
% feedrate = 0.05;  % feedrate [m/s]
feed = 3000;                % feed rate in mm/min
feedrate = feed/(1000*60);  % feed rate in m/s

% Circular trajectory
radius = 0.05;   % radius of circular trajectory

[xCirc, xCircDot, xCircDDot] = circleRef(radius,feedrate,T,0);
[yCirc, yCircDot, yCircDDot] = circleRef(radius,feedrate,T,1);

% Sharp corner trajectory
x0 = 0.025;  % starting position
d = 0.05;    % travel distance

[xSharp,xSharpDot,xSharpDDot,ySharp,ySharpDot,ySharpDDot]=sharpRef(x0,d,feedrate,T);

figure;
plot(xCirc*1000,yCirc*1000);
xlabel('X position (mm)');
ylabel('Y position (mm)');
% exportgraphics(gcf,'traj_circle.pdf','ContentType','vector')

figure;
plot(xSharp*1000,ySharp*1000);
xlabel('X position (mm)');
ylabel('Y position (mm)');
text(15, 15, '1','FontSize',14)
text(-15, 15, '2','FontSize',14)
text(-15, -15, '3','FontSize',14)
text(15, -15, '4','FontSize',14)
text(17.5,0, '$(x_0,0)$','FontSize',14)
text(-23.5,0, '$(-x_0,0)$','FontSize',14)
text(3.5,23, '$(0,y_f)$','FontSize',14)
text(-10.5,-23, '$(0,-y_f)$','FontSize',14)
% exportgraphics(gcf,'traj_sharp.pdf','ContentType','vector')
