function [uBar,kHat] = asmc(e,eDot,xDot,rDDot,kHat,T,asmcParams,modelParams)
%
%   Function to calculate control input for ASMC
%
%   Usage:
%               [uBar, kHat] = asmc(e,eDot,xDot,rDDot,kHat,T,asmcParams,modelParams)
%
%   Definitions:
%               uBar = uBar(t)
%               kHat = kHat(t)
%               e = e(t)
%               eDot = eDot(t)
%               xDot = xDot(t)
%               rDDot = rDDot(t)
%               T := sampling time
%               asmcParams := structure with asmc parameters
%               modelParams := structure with model parameters

lambda = asmcParams.lambda;
kBar = asmcParams.kBar;
Beta = asmcParams.Beta;
gamma = asmcParams.gamma;
eMax = asmcParams.eMax;
epsilon = asmcParams.epsilon;
zeta = asmcParams.zeta;
xi = asmcParams.xi;

Je = modelParams.inertia;
Be = modelParams.damping;
L = modelParams.coulomb;
fs = modelParams.breakFriction;
vs = modelParams.stribeckVelocity;

if abs(e) <= eMax
    eTilde = e;
    eTildeDot = eDot;
elseif abs(e) > eMax
    eTilde = eMax*sign(e);
    eTildeDot = 0;
end

phi = Beta*(exp(-kBar*eTilde) + exp(kBar*eTilde))/2;
phiDot = Beta*kBar*eTildeDot*(exp(kBar*eTilde) - exp(-kBar*eTilde))/2;

a = lambda + phi*gamma;
sBar = a*e + eDot;

if kHat > zeta
    kHatDot = xi*abs(sBar)*sign(abs(sBar) - epsilon);
else
    kHatDot = zeta;
end

kHat = kHat + T*kHatDot;  % integrate kHatDot to get kHat

uBar = Je*(rDDot + a*eDot + kHat*sBar + phiDot*gamma*e) + Be*xDot;