function [coeffD, coeffZPET] = zpet(Je, Be, PO, ts, T)
% Calculates coefficients for difference equation implementation of ZPET +
% D(z) control.


Gs = tf(1, [Je Be 0]);
Gz = c2d(Gs,T);
z_tf = tf([1 0],1,T);
[pole_G,zero_G] = pzmap(Gz);

% PO = 0;
% ts = 0.05;
zeta = 17.2/(PO+19.7);
omega_n = 4.6/(zeta*ts);
poly_s = [1 2*zeta*omega_n omega_n^2];
roots_s = roots(poly_s);
poles_H = exp(roots_s*T);
denom_H = conv([1 -poles_H(1)], [1 -poles_H(2)]);

g = (1 + denom_H(2) + denom_H(3))/(1 - zero_G);

Hz = g*(z_tf - zero_G)/(z_tf^2 + denom_H(2)*z_tf + denom_H(3));
Dz = Hz/(Gz*(1-Hz));
Dz = minreal(Dz,0.01);

a1 = Dz.Denominator{1}(2);  % coefficients for difference eqn of D(z)
b1 = Dz.Numerator{1}(1);
b2 = Dz.Numerator{1}(2);

coeffD = [a1, b1, b2];

Gz_inv = 1/Gz;

temp1 = Gz_inv.Denominator{1}(2);
temp2 = Gz_inv.Denominator{1}(3);

c1 = temp2/temp1;           % coefficients for difference eqn of ZPET
c2 = 1/temp1;
c3 = Gz_inv.Numerator{1}(2)/temp1;
c4 = Gz_inv.Numerator{1}(3)/temp1;

coeffZPET = [c1, c2, c3, c4];