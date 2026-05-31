clear;
close all;
%%
T = 0.0002;
N=100; % number of points
t=T*(0:(N-1)); % time vector

Be = 467.2;
L=45.5;      % Coulomb friction [N]
fs=70;       % break-away friction (Stribeck model) [N]
vs=2.25e-3;  % Stribeck velocity [m/s]

v = t;
fstri = zeros(1,N);
fc = zeros(1,N);
fv = zeros(1,N);

for i=2:N-1
    if v(i) == 0
        fstri(i) = fs-L;
        fc(i) = fs-L;
        fv(i) = Be*v(i);
    else
        fstri(i) = Be*v(i) + (fs-L)*exp(-abs(v(i))/vs)*sign(v(i));
        fc(i) = Be*v(i) + L*sign(v(i));
        fv(i) = Be*v(i);
    end
end

fstri = fstri(1:end-1);
fc = fc(1:end-1);
fv = fv(1:end-1);
v = v(1:end-1);

f1 = figure;
f1.Position(1) = 800;
subplot(3,1,1)
plot(v*1000,fv,'k');
ylabel('Friction (N)');
title('Viscous');

subplot(3,1,2)
plot(v*1000,fc,'k');
ylabel('Friction (N)');
title('Coulomb');

subplot(3,1,3)
plot(v*1000,fstri,'k');
xlabel('Velocity (mm/s)');
ylabel('Friction (N)');
title('Stribeck');
% exportgraphics(gcf,'friction_models.pdf','ContentType','vector')

