function [x, xDot, xDDot] = plant(u,x1,xDot1,fcut,T,modelParams,fric_type)
%
%   Function to calculate ball screw feed drive dynamics
%
%   Usage:
%                   [x, xDot, xDDot] = plant(u, x1, xDot1, fcut, T, modelParams, fric_type)
%
%   Definitions:
%                   x = x(t+1)
%                   xDot = xDot(t+1)
%                   xDDot = xDDot(t)
%                   u = u(t), actuator force
%                   x1 = x(t)
%                   xDot1 = xDot(t)
%                   fcut := external cutting force disturbance
%                   T := sampling time
%                   modelParams := structure with model parameters
%                   fric_type := 1 viscous, 2 Coulomb, 3 Stribeck
% 

Je = modelParams.inertia;
Be = modelParams.damping;
L = modelParams.coulomb;
fs = modelParams.breakFriction;
vs = modelParams.stribeckVelocity;

if fric_type == 1               % Only viscous damping
    xDDot = (u-Be*xDot1-fcut)/Je;    
    xDot = xDot1 + T*xDDot;     % Calculate velocity via Euler integration
    x = x1 + T*xDot1;           % Calculate position via Euler integration
elseif fric_type == 2           % Viscous + Coulomb friction
    xDDot = (u-Be*xDot1-L*sign(xDot1)-fcut)/Je;
    xDot = xDot1 + T*xDDot;
    x = x1 + T*xDot1;
elseif fric_type == 3           % Viscous + Coulomb + Stribeck
    if (xDot1 == 0) && (abs(u) < fs)
        % If the velocity is zero and the applied force is less than the
        % break-away friction, then the velocity remains zero and the only
        % force acting on the system is the applied force. fs is the
        % break-away friction.
        xDDot = 0;
        xDot = 0;
        x = x1;
    else
        xDDot = (u-Be*xDot1-(L+(fs-L)*exp(-abs(xDot1)/vs))*sign(xDot1)-fcut)/Je;
        xDot = xDot1 + T*xDDot;
        x = x1 + T*xDot1;
    end
end
