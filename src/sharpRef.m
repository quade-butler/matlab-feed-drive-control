function [x,xDot,xDDot,y,yDot,yDDot] = sharpRef(startPos,travelLength,feedrate,T)
%
%   Function to create sharp corner trajectory for xy feed
%   table. Output array size will depend on the sampling interval.
%
%   Usage:
%       [x,xDot,xDDot,y,yDot,yDDot] = sharpRef(startPos,travelLength,feedrate,T)
%

d = travelLength;
x0 = startPos;
v = feedrate;

x1 = x0:-v*T:0;
y1 = 0:v*T:d/2;
x2 = x1(end):-v*T:-x0;
x2(1) = [];  % removes overlapping entries
y2 = y1(end):-v*T:0;
y2(1) = [];
x3 = x2(end):v*T:0;
x3(1) = [];
y3 = y2(end):-v*T:-d/2;
y3(1) = [];
x4 = x3(end):v*T:x0;
x4(1) = [];
y4 = y3(end):v*T:0;
y4(1) = [];

x = [x1 x2 x3 x4];
xDot = [-v*ones(1,length(x1)) -v*ones(1,length(x2)) v*ones(1,length(x3))...
    v*ones(1,length(x4))];
xDDot = zeros(1,length(x));
y = [y1 y2 y3 y4];
yDot = [v*ones(1,length(y1)) -v*ones(1,length(y2)) -v*ones(1,length(y3))...
    v*ones(1,length(y4))];
yDDot = zeros(1,length(y));