%%
clear;
close all;
%% 25% immersion, 1 tooth engaged, aluminum.

steps_rev = 100;
Nt = 4;
omega = 10e3;

temp = round(steps_rev/Nt);
steps_rev = temp*Nt;

dphi = 360/steps_rev;
dt = 60/(steps_rev*omega);

phi = 0:dphi:(steps_rev-1)*dphi;
phi_e = 60;
phi_s = 0;

teeth = 1:(steps_rev/Nt):(Nt-1)*steps_rev/Nt + 1;

ft = 0.0750;    % [mm/tooth]
kt = 750;       % [N/mm^2]
kn = 250;       % [N/mm^2]
b = 5;          % [mm]

t = dt*(0:(steps_rev-1));

fx = zeros(1,steps_rev);
fy = zeros(1,steps_rev);


for i=1:steps_rev
    for j=1:Nt
        if teeth(j) ~= steps_rev+1
            if phi(teeth(j)) > phi_s && phi(teeth(j)) < phi_e
                h = ft*sin(phi(teeth(j))*pi/180);
                Fn = kn*b*h;
                Ft = kt*b*h;
                fx(i) = Ft*cos(phi(teeth(j))*pi/180) + Fn*sin(phi(teeth(j))*pi/180);
                fy(i) = Ft*sin(phi(teeth(j))*pi/180) - Fn*cos(phi(teeth(j))*pi/180);
            end
        end
        teeth(j) = teeth(j) + 1;
        if teeth(j) == steps_rev+1
            teeth(j) = 1;
        end
    end
end


plot(t,fx);
hold on;
plot(t,fy);
plot(t,sqrt(fx.^2 + fy.^2),'k');
ylabel('Force (N)');
xlabel('Time (s)');
legend('$F_x$','$F_y$','$F_{cut}$','Orientation','horizontal')
% exportgraphics(gcf,'cutting_force.pdf','ContentType','vector')
