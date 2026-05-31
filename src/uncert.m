function [nu,mu] = uncert(z,zDot,mu,T,uncertParams)
%
%   Function to calculate uncertainty compensation for (A)SMCU.
%
%   Usage:
%               [nu, mu] = uncert(z,zDot,mu,T,uncertParams)
%
%   Definitions:
%               z = z(t)        % uncertainty in position; x(i) - xRef(i)  
%               zDot = zDot(t)  % uncertainty in velocity; xDot(i) - xRefDot(i)  
%               mu = mu(t)      % SMCU gain
%               T := sampling time
%               uncertParams := SMCU parameters

alpha = uncertParams.alpha;
rho = uncertParams.rho;
delta = uncertParams.delta;

s = alpha*z + zDot;

muDot = rho*abs(s);
mu = mu + T*muDot;

if abs(s) <= delta
    if s == 0
        nu = -alpha*zDot - mu*s/(abs(s)+delta);  % to avoid division by zero
    else
        nu = -alpha*zDot - mu*s/(abs(s)+delta) - 2*mu*s/abs(s);
    end
    % The above line is the equation used in the source paper.
    % However, it runs into numerical issues when s = 0. So, I removed the
    % term that causes this issue when s = 0 (line 30). The paper itself did 
    % not address this issue specifically. It only mentioned changing the 
    % definition of the sign() function when abs(s) <= delta.
else
    nu = -alpha*zDot - mu*sign(s) - 2*mu*s/abs(s);
end

