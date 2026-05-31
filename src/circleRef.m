function [r, rDot, rDDot] = circleRef(radius, feedrate, T, toggle)
%
%   Function to create circular trajectory for one feed drive axis based on
%   uniform circular motion.
% 
%   Toggle is used to switch between sin/cos curves.
%
%   Usage:
%               [r, rDot, rDDot] = circleRef(radius, feedrate, points, toggle)
%
%   Definitions:
%               r - [1,N] array
%               rDot - [1,N] array
%               rDDOt - [1,N] array
%               radius - desired radius
%               feedrate - desired feedrate (tangential speed)
%               points - number of data points
%               toggle - switch b/w sin & cos

% theta = (feedrate/radius)*linspace(0,2*pi,points);  % theta = omega*time
% thetaDot = feedrate/radius;                         % omega = speed/radius

theta = 0:(feedrate/radius)*T:2*pi;
thetaDot = feedrate/radius;  % omega = speed/radius

if toggle == 0
    r = radius*cos(theta);
    rDot = -radius*thetaDot.*sin(theta);
    rDDot = -radius*thetaDot^2*cos(theta);
elseif toggle == 1
    r = radius*sin(theta);
    rDot = radius*thetaDot.*cos(theta);
    rDDot = -radius*thetaDot^2*sin(theta);
end