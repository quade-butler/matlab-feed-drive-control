function [ku1,ku2,ke0,ke1,ke2] = pidfn(Kp,Ki,Kd,N,T)
% Calculates coefficients for difference equation implementation of PID

a0 = 1+N*T;
a1 = -(2+N*T);
a2 = 1;
b0 = Kp*(1+N*T) + Ki*T*(1+N*T) + Kd*N;
b1 = -(Kp*(2+N*T) + Ki*T + 2*Kd*N);
b2 = Kp + Kd*N;

ku1 = a1/a0; 
ku2 = a2/a0; 
ke0 = b0/a0; 
ke1 = b1/a0; 
ke2 = b2/a0;