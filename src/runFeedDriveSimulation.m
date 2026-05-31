function results = runFeedDriveSimulation(config)
%RUNFEEDDRIVESIMULATION Simulate feed-drive tracking controllers.
%
%   results = runFeedDriveSimulation(config) runs the configured
%   deterministic simulation and returns trajectories, errors, inputs, and
%   performance metrics. Use defaultConfig() to build a valid config struct.

if nargin == 0
    config = defaultConfig();
end

config = validateConfig(config);
rng(config.randomSeed);

[summary_figs, control_method] = controllerFlag(config.controller);
noise_type = booleanFlag(config.noise);
dist_type = booleanFlag(config.disturbance);
sat_type = booleanFlag(config.saturation);
model_type = modelFlag(config.modelCase);
fric_type = frictionFlag(config.friction);

%% Sampling Period
T=0.0002; % sampling period (same as used in Msukwa et al.)

%% Trajectory Generation (reference signals)
feed = 3000;                % feed rate in mm/min
reference = generateReferenceTrajectory(config.trajectory, T, feed);
rx = reference.x;
rxDot = reference.xDot;
rxDDot = reference.xDDot;
ry = reference.y;
ryDot = reference.yDot;
ryDDot = reference.yDDot;

N = length(rx);
t=T*(0:(N-1));  % time vector

%% Plant Parameters
% A suffix of '1' denotes the x-axis; '2' denotes the y-axis
% Ball screw & friction parameters
p1=0.01;        % ball screw lead [m]
p2=0.01;
l1=45.5;        % Coulomb friction [N]
l2=54.80;
fs1=70;         % break-away friction (Stribeck model) [N]
fs2=70;
vs1=2.25e-3;    % Stribeck velocity [m/s]
vs2=2.25e-3;
encRes1 = 76.29*10e-9;  % encoder resolution

% Workpiece mass
Me = 30.0;      % workpiece mass [kg]

% Equivalent parameters
Ke1 = 124.76;           % motor torque constant
Be1 = 467.2;            % damping [Ns/m]

Ke2 = 124.76;
Be2 = 631.0;

if model_type == 1
    Je1 = 88.08;  % inertia [Ns2/m = kg] (this is actually an equivalent mass)
    Je2 = 97.90;
elseif model_type == 2
    Je1 = 88.08+Me;
    Je2 = 97.90+Me;
elseif model_type == 3
    Je1 = 88.08-Me;
    Je2 = 97.90-Me;
end

Je1static = 88.08;
Je2static = 97.90;

xAxisParams = struct('inertia',Je1,'damping',Be1,'torque',Ke1,'coulomb',...
    l1,'breakFriction',fs1,'stribeckVelocity',vs1);  % for plant function

xAxisStatic = struct('inertia',Je1static,'damping',Be1,'torque',Ke1,'coulomb',...
    l1,'breakFriction',fs1,'stribeckVelocity',vs1);  % for (A)SMC(U) functions

yAxisParams = struct('inertia',Je2,'damping',Be2,'torque',Ke2,'coulomb',...
    l2,'breakFriction',fs2,'stribeckVelocity',vs2);

yAxisStatic = struct('inertia',Je2static,'damping',Be2,'torque',Ke2,'coulomb',...
    l2,'breakFriction',fs2,'stribeckVelocity',vs2);

%% Reference Model
% Parameters
Je1Ref = 88.08;
Je2Ref = 97.90;
    
Be1Ref = 467.2;
Be2Ref = 631.0;

% X-axis
A1 = [0 1; 0 -Be1Ref/Je1Ref];
B1 = [0; 1/Je1Ref];
C1 = [1 0; 0 0];
D1 = 0;

refModel1 = ss(A1,B1,C1,D1);
Gz1 = c2d(refModel1,T);

Phi1 = Gz1.A;
Gamma1 = Gz1.B;

% Y-axis
A2 = [0 1; 0 -Be2Ref/Je2Ref];
B2 = [0; 1/Je2Ref];
C2 = [1 0; 0 0];
D2 = 0;

refModel2 = ss(A2,B2,C2,D2);
Gz2 = c2d(refModel2,T);

Phi2 = Gz2.A;
Gamma2 = Gz2.B;

%% Controller Parameters
% PID
Kpx=50e3;  % x-axis gains
Kix=30e3;
Kdx=5e3;
Nx = 20;

[ku1x,ku2x,ke0x,ke1x,ke2x] = pidfn(Kpx,Kix,Kdx,Nx,T);

Kpy=50e3;  % y-axis gains
Kiy=30e3;
Kdy=5e3;
Ny = 20;

[ku1y,ku2y,ke0y,ke1y,ke2y] = pidfn(Kpy,Kiy,Kdy,Ny,T);

% P-PI
Kppx=200;  % x-axis gains
Kvpx=2488;
Kvix=6.7;

we0x = Kvpx*(Kvix*T+1);
we1x = Kvpx;

Kppy=200;  % y-axis gains
Kvpy=2488;
Kviy=6.7;

we0y = Kvpy*(Kviy*T+1);
we1y = Kvpy;

% ASMCU/ASMC/SMCU/SMC
lambda1 = 510;      % sliding surface linear parameter
kBar1 = 100;        % variation rate for phi1 (nonlinear function of error)
k1 = 1000;          % static SMC gain (SMC/SMCU)
kHatU1 = k1;        % adaptive SMC gain (ASMCU)
kHat1 = k1;         % adaptive SMC gain (ASMC)
Beta1 = 5;          % final damping ratio
gamma1 = 1.5;       % assists when adjust damping ratio
eMax1 = 0.0001;     % maximum error
epsilon1 = 0.001;
zeta1 = 0.0001;
xi1 = 10;

alpha1 = 10;        % used for uncertainty compensation
rho1 = 3;
delta1 = 0.1;

XasmcParams = struct('lambda',lambda1,'kBar',kBar1,'kHat',kHat1,'Beta',Beta1,...
    'gamma',gamma1,'eMax',eMax1,'epsilon',epsilon1,'zeta',zeta1,'xi',xi1);
XuncertParams = struct('alpha',alpha1,'rho',rho1,'delta',delta1);

lambda2 = 510;
kBar2 = 100;
k2 = 1000;
kHatU2 = k2;
kHat2 = k2;
Beta2 = 5;
gamma2 = 1.5;
eMax2 = 0.0001;
epsilon2 = 0.001;
zeta2 = 0.0001;
xi2 = 10;

alpha2 = 10;
rho2 = 3;
delta2 = 0.1;

YasmcParams = struct('lambda',lambda2,'kBar',kBar2,'kHat',kHat2,'Beta',Beta2,...
    'gamma',gamma2,'eMax',eMax2,'epsilon',epsilon2,'zeta',zeta2,'xi',xi2);
YuncertParams = struct('alpha',alpha2,'rho',rho2,'delta',delta2);

% ZPET + D(z)
PO = 0;
ts = 0.05;

[Dx, ZPETx] = zpet(Je1static, Be1Ref, PO, ts, T);  % x-axis coefficients
[Dy, ZPETy] = zpet(Je2static, Be2Ref, PO, ts, T);  % y-axis coefficients

%% Cutting Force Disturbance
if dist_type == 1
    steps_rev = 100;    % steps per revolution of cutter
    Nt = 4;             % # of teeth on cutter
    omega = 10e3;       % speed of spindle [rpm]
    
    temp = round(steps_rev/Nt);
    steps_rev = temp*Nt;
    
    dphi = 360/steps_rev;
    dt = 60/(steps_rev*omega);
    
    phi = 0:dphi:(steps_rev-1)*dphi;  % cutter angle (vector)
    phi_s = 0;  % tooth entry angle
    phi_e = 60; % tooth exit angle
    
    
    teeth = 1:(steps_rev/Nt):(Nt-1)*steps_rev/Nt + 1;
    
    ft = feed/(omega*Nt);   % feed per tooth [mm/tooth]
    kt = 750;   % [N/mm^2]
    kn = 250;   % [N/mm^2]
    b = 5;      % depth of cut [mm]
    
    rev = round(omega*T*N/60);  % # of revolutions over simulation
    
    tc = dt*(0:(steps_rev*rev-1));  % time vector for cutting forces
    
    fx_temp = zeros(1,steps_rev*rev);
    fy_temp = zeros(1,steps_rev*rev);
    
    for n=1:rev
        for i=1:steps_rev*rev
            for j=1:Nt
                if teeth(j) ~= steps_rev+1
                    if phi(teeth(j)) > phi_s && phi(teeth(j)) < phi_e
                        ht = ft*sin(phi(teeth(j))*pi/180);
                        Fn = kn*b*ht;
                        Ft = kt*b*ht;
                        fx_temp(i) =Ft*cos(phi(teeth(j))*pi/180) + Fn*sin(phi(teeth(j))*pi/180);
                        fy_temp(i) =Ft*sin(phi(teeth(j))*pi/180) - Fn*cos(phi(teeth(j))*pi/180);
                    end
                end
                teeth(j) = teeth(j) + 1;
                if teeth(j) == steps_rev+1
                    teeth(j) = 1;
                end
            end
        end
    end
    
    fx = interp1(tc,fx_temp,t,'linear','extrap');  % downsample force vector to fit simulation time vector
    fy = interp1(tc,fy_temp,t,'linear','extrap');
    fcut_down = sqrt(fx.^2 + fy.^2);
end

%% Initializations
% Plant initializations
[xPID, xPIDDot, xPIDDDot] = deal(zeros(1,N));   % x-axis
sensedPIDx = zeros(2,N);

[xPPI, xPPIDot, xPPIDDot] = deal(zeros(1,N));
sensedPPIx = zeros(2,N);

[xSMC, xSMCDot, xSMCDDot] = deal(zeros(1,N));
sensedSMCx = zeros(2,N);

[xSMCU, xSMCUDot, xSMCUDDot] = deal(zeros(1,N));
sensedSMCUx = zeros(2,N);

[xASMC, xASMCDot, xASMCDDot] = deal(zeros(1,N));
sensedASMCx = zeros(2,N);

[xASMCU, xASMCUDot, xASMCUDDot] = deal(zeros(1,N));
sensedASMCUx = zeros(2,N);

[xZPET, xZPETDot, xZPETDDot] = deal(zeros(1,N));
sensedZPETx = zeros(2,N);

[yPID, yPIDDot, yPIDDDot] = deal(zeros(1,N));   % y-axis
sensedPIDy = zeros(2,N);

[yPPI, yPPIDot, yPPIDDot] = deal(zeros(1,N));
sensedPPIy = zeros(2,N);

[ySMC, ySMCDot, ySMCDDot] = deal(zeros(1,N));
sensedSMCy = zeros(2,N);

[ySMCU, ySMCUDot, ySMCUDDot] = deal(zeros(1,N));
sensedSMCUy = zeros(2,N);

[yASMC, yASMCDot, yASMCDDot] = deal(zeros(1,N));
sensedASMCy = zeros(2,N);

[yASMCU, yASMCUDot, yASMCUDDot] = deal(zeros(1,N));
sensedASMCUy = zeros(2,N);

[yZPET, yZPETDot, yZPETDDot] = deal(zeros(1,N));
sensedZPETy = zeros(2,N);

% Reference model initialization
xRefASMCU = zeros(2,N);  % x-axis reference model states
zxRefASMCU = zeros(1,N); % x-axis position measurement

xRefSMCU = zeros(2,N);
zxRefSMCU = zeros(1,N);

yRefASMCU = zeros(2,N);  % y-axis reference model states
zyRefASMCU = zeros(1,N); % y-axis position measurement

yRefSMCU = zeros(2,N);  % y-axis reference model states
zyRefSMCU = zeros(1,N); % y-axis position measurement

[xPID, xPIDDot, xPIDDDot, sensedPIDx] = initializeControllerState(...
    xPID, xPIDDot, xPIDDDot, sensedPIDx, rx, rxDot, rxDDot);
[xPPI, xPPIDot, xPPIDDot, sensedPPIx] = initializeControllerState(...
    xPPI, xPPIDot, xPPIDDot, sensedPPIx, rx, rxDot, rxDDot);
[xSMC, xSMCDot, xSMCDDot, sensedSMCx] = initializeControllerState(...
    xSMC, xSMCDot, xSMCDDot, sensedSMCx, rx, rxDot, rxDDot);
[xSMCU, xSMCUDot, xSMCUDDot, sensedSMCUx] = initializeControllerState(...
    xSMCU, xSMCUDot, xSMCUDDot, sensedSMCUx, rx, rxDot, rxDDot);
[xASMC, xASMCDot, xASMCDDot, sensedASMCx] = initializeControllerState(...
    xASMC, xASMCDot, xASMCDDot, sensedASMCx, rx, rxDot, rxDDot);
[xASMCU, xASMCUDot, xASMCUDDot, sensedASMCUx] = initializeControllerState(...
    xASMCU, xASMCUDot, xASMCUDDot, sensedASMCUx, rx, rxDot, rxDDot);
[xZPET, xZPETDot, xZPETDDot, sensedZPETx] = initializeControllerState(...
    xZPET, xZPETDot, xZPETDDot, sensedZPETx, rx, rxDot, rxDDot);

[yPID, yPIDDot, yPIDDDot, sensedPIDy] = initializeControllerState(...
    yPID, yPIDDot, yPIDDDot, sensedPIDy, ry, ryDot, ryDDot);
[yPPI, yPPIDot, yPPIDDot, sensedPPIy] = initializeControllerState(...
    yPPI, yPPIDot, yPPIDDot, sensedPPIy, ry, ryDot, ryDDot);
[ySMC, ySMCDot, ySMCDDot, sensedSMCy] = initializeControllerState(...
    ySMC, ySMCDot, ySMCDDot, sensedSMCy, ry, ryDot, ryDDot);
[ySMCU, ySMCUDot, ySMCUDDot, sensedSMCUy] = initializeControllerState(...
    ySMCU, ySMCUDot, ySMCUDDot, sensedSMCUy, ry, ryDot, ryDDot);
[yASMC, yASMCDot, yASMCDDot, sensedASMCy] = initializeControllerState(...
    yASMC, yASMCDot, yASMCDDot, sensedASMCy, ry, ryDot, ryDDot);
[yASMCU, yASMCUDot, yASMCUDDot, sensedASMCUy] = initializeControllerState(...
    yASMCU, yASMCUDot, yASMCUDDot, sensedASMCUy, ry, ryDot, ryDDot);
[yZPET, yZPETDot, yZPETDDot, sensedZPETy] = initializeControllerState(...
    yZPET, yZPETDot, yZPETDDot, sensedZPETy, ry, ryDot, ryDDot);

[xRefASMCU, zxRefASMCU] = initializeReferenceState(xRefASMCU, zxRefASMCU, rx, rxDot);
[xRefSMCU, zxRefSMCU] = initializeReferenceState(xRefSMCU, zxRefSMCU, rx, rxDot);
[yRefASMCU, zyRefASMCU] = initializeReferenceState(yRefASMCU, zyRefASMCU, ry, ryDot);
[yRefSMCU, zyRefSMCU] = initializeReferenceState(yRefSMCU, zyRefSMCU, ry, ryDot);

% Uncertainty compensator
zASMCUx = zeros(1,N);       % position uncertainty
zASMCUDotx = zeros(1,N);    % velocity uncertainty
muASMCUx = zeros(1,N);      % static gain for uncertainty compensation
nuASMCUx = zeros(1,N);      % uncertainty compensated input

zASMCUy = zeros(1,N);
zASMCUDoty = zeros(1,N);
muASMCUy = zeros(1,N);
nuASMCUy = zeros(1,N);

zSMCUx = zeros(1,N);
zSMCUDotx = zeros(1,N);
muSMCUx = zeros(1,N);
nuSMCUx = zeros(1,N);

zSMCUy = zeros(1,N);
zSMCUDoty = zeros(1,N);
muSMCUy = zeros(1,N);
nuSMCUy = zeros(1,N);

% PID Controller initialization
uPIDx = zeros(1,N);
uPIDy = zeros(1,N);

% P-PI Controller initialization
uPPIx = zeros(1,N);
uPPIy = zeros(1,N);

% ASMC(U)/SMC(U) initialization
uASMCUx = zeros(1,N);    % ASMCU output signal
uASMCUtotalx = zeros(1,N);
uASMCUy = zeros(1,N);
uASMCUtotaly = zeros(1,N);

uASMCx = zeros(1,N);     % ASMC output signal
uASMCy = zeros(1,N);

uSMCUx = zeros(1,N);     % SMCU output signal
uSMCUtotalx = zeros(1,N);
uSMCUy = zeros(1,N);
uSMCUtotaly = zeros(1,N);

uSMCx = zeros(1,N);      % SMC output signal
uSMCy = zeros(1,N);

% ZPET + D(z) initialization
uDx = zeros(1,N);       % D(z) output
uZPETx = zeros(1,N);    % ZPET output

uDy = zeros(1,N);
uZPETy = zeros(1,N);

% Error signals
ePPIx = zeros(1,N);
eDotPPIx = zeros(1,N);
ePIDx = zeros(1,N);
eDotPIDx = zeros(1,N);
eASMCUx = zeros(1,N);
eDotASMCUx = zeros(1,N);
eSMCUx = zeros(1,N);
eDotSMCUx = zeros(1,N);
eASMCx = zeros(1,N);
eDotASMCx = zeros(1,N);
eSMCx = zeros(1,N);
eDotSMCx = zeros(1,N);
eZPETx = zeros(1,N);
eDotZPETx = zeros(1,N);

ePPIy = zeros(1,N);
eDotPPIy = zeros(1,N);
ePIDy = zeros(1,N);
eDotPIDy = zeros(1,N);
eASMCUy = zeros(1,N);
eDotASMCUy = zeros(1,N);
eSMCUy = zeros(1,N);
eDotSMCUy = zeros(1,N);
eASMCy = zeros(1,N);
eDotASMCy = zeros(1,N);
eSMCy = zeros(1,N);
eDotSMCy = zeros(1,N);
eZPETy = zeros(1,N);
eDotZPETy = zeros(1,N);

%% Simulation
alpha = 0.7;  % smoothing parameter for filtering sensed velocity
for i=3:N-1
    %% Cutting Force Disturbance
    if dist_type == 1
        fcutx = fx(i);
        fcuty = fy(i);
    elseif dist_type == 2
        fcutx = 0;
        fcuty = 0;
    end
    %% PID Control
    if summary_figs == 1 || control_method == 1
        % X-axis
        % Errors
        ePIDx(i) = rx(i) - sensedPIDx(1,i);
    
        % Control law
        uPIDx(i) = -ku1x*uPIDx(i-1) - ku2x*uPIDx(i-2) + ke0x*ePIDx(i) +...
            ke1x*ePIDx(i-1) + ke2x*ePIDx(i-2);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uPIDx(i)) > 20*Ke1
                uPIDx(i) = 20*Ke1*sign(uPIDx(i));
            end
        end
        
        % Plant
        [xPID(i+1),xPIDDot(i+1),xPIDDDot(i)] = plant(uPIDx(i),...
            xPID(i),xPIDDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedPIDx(1,i+1) = round(xPID(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedPIDx(1,i+1) = xPID(i+1);
        end
        sensedPIDx(2,i+1) = alpha*sensedPIDx(2,i) + ...
            (1 - alpha)*(sensedPIDx(1,i+1)-sensedPIDx(1,i))/T;
    
        % Y-axis
        % Errors
        ePIDy(i) = ry(i) - sensedPIDy(1,i);
    
        % Control law
        uPIDy(i) = -ku1y*uPIDy(i-1) - ku2y*uPIDy(i-2) + ke0y*ePIDy(i) +...
            ke1y*ePIDy(i-1) + ke2y*ePIDy(i-2);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uPIDy(i)) > 20*Ke2
                uPIDy(i) = 20*Ke2*sign(uPIDy(i));
            end
        end
        
        % Plant
        [yPID(i+1),yPIDDot(i+1),yPIDDDot(i)] = plant(uPIDy(i),...
            yPID(i),yPIDDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedPIDy(1,i+1) = round(yPID(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedPIDy(1,i+1) = yPID(i+1);
        end
        sensedPIDy(2,i+1) = alpha*sensedPIDy(2,i) + ...
            (1 - alpha)*(sensedPIDy(1,i+1)-sensedPIDy(1,i))/T;
    end 
    %% P-PI Control
    if summary_figs == 1 || control_method == 2
        % X-axis
        % Error
        ePPIx(i) = rx(i) - sensedPPIx(1,i);
    
        % Control output
        eDotPPIx(i) = Kppx*ePPIx(i) - sensedPPIx(2,i);
        uPPIx(i) = uPPIx(i-1) + we0x*eDotPPIx(i) - we1x*eDotPPIx(i-1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uPPIx(i)) > 20*Ke1
                uPPIx(i) = 20*Ke1*sign(uPPIx(i));
            end
        end
    
        % Plant
        [xPPI(i+1),xPPIDot(i+1),xPPIDDot(i)] = plant(uPPIx(i),...
            xPPI(i),xPPIDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedPPIx(1,i+1) = round(xPPI(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2  
            sensedPPIx(1,i+1) = xPPI(i+1);
        end
        sensedPPIx(2,i+1) = alpha*sensedPPIx(2,i) + ...
            (1 - alpha)*(sensedPPIx(1,i+1)-sensedPPIx(1,i))/T;
    
        % Y-axis
        % Error
        ePPIy(i) = ry(i) - sensedPPIy(1,i);
    
        % Control output
        eDotPPIy(i) = Kppy*ePPIy(i) - sensedPPIy(2,i);
        uPPIy(i) = uPPIy(i-1) + we0y*eDotPPIy(i) - we1y*eDotPPIy(i-1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uPPIy(i)) > 20*Ke2
                uPPIy(i) = 20*Ke2*sign(uPPIy(i));
            end
        end
    
        % Plant
        [yPPI(i+1),yPPIDot(i+1),yPPIDDot(i)] = plant(uPPIy(i),...
            yPPI(i),yPPIDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedPPIy(1,i+1) = round(yPPI(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedPPIy(1,i+1) = yPPI(i+1);
        end
        sensedPPIy(2,i+1) = alpha*sensedPPIy(2,i) + ...
            (1 - alpha)*(sensedPPIy(1,i+1)-sensedPPIy(1,i))/T;
    end
    %% ZPET + D(z)
    if summary_figs == 1 || control_method == 3
        % X-axis
        % Error
        eZPETx(i) = rx(i) - sensedZPETx(1,i);
        
        % Control output
        uDx(i) = -Dx(1)*uDx(i-1) + Dx(2)*eZPETx(i) + Dx(3)*eZPETx(i-1);
        uZPETx(i) = -ZPETx(1)*uZPETx(i-1) + ZPETx(2)*rx(i+1) + ZPETx(3)*rx(i)...
            + ZPETx(4)*rx(i-1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uZPETx(i)) > 20*Ke1
                uZPETx(i) = 20*Ke1*sign(uZPETx(i));
            end
        end
    
        % Plant
        [xZPET(i+1),xZPETDot(i+1),xZPETDDot(i)] = plant(uDx(i)+uZPETx(i),xZPET(i),...
            xZPETDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedZPETx(1,i+1) = round(xZPET(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedZPETx(1,i+1) = xZPET(i+1);
        end
        sensedZPETx(2,i+1) = alpha*sensedZPETx(2,i) + ...
            (1 - alpha)*(sensedZPETx(1,i+1)-sensedZPETx(1,i))/T;
    
        % Y-axis
        % Error
        eZPETy(i) = ry(i) - sensedZPETy(1,i);
        
        % Control output
        uDy(i) = -Dy(1)*uDy(i-1) + Dy(2)*eZPETy(i) + Dy(3)*eZPETy(i-1);
        uZPETy(i) = -ZPETy(1)*uZPETy(i-1) + ZPETy(2)*ry(i+1) + ZPETy(3)*ry(i)...
            + ZPETy(4)*ry(i-1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uZPETy(i)) > 20*Ke2
                uZPETy(i) = 20*Ke2*sign(uZPETy(i));
            end
        end
    
        % Plant
        [yZPET(i+1),yZPETDot(i+1),yZPETDDot(i)] = plant(uDy(i)+uZPETy(i),yZPET(i),...
            yZPETDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedZPETy(1,i+1) = round(yZPET(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedZPETy(1,i+1) = yZPET(i+1);
        end
        sensedZPETy(2,i+1) = alpha*sensedZPETy(2,i) + ...
            (1 - alpha)*(sensedZPETy(1,i+1)-sensedZPETy(1,i))/T;
    end
    %% SMC
    if summary_figs == 1 || control_method == 4
        % X-axis
        % Errors
        eSMCx(i) = rx(i) - sensedSMCx(1,i);
        eDotSMCx(i) = rxDot(i) - sensedSMCx(2,i);
    
        if isnan(eSMCx(i))
            break
        end
    
        % SMC
        [uSMCx(i),k1] = smc(eSMCx(i),eDotSMCx(i),sensedSMCx(2,i),...
            rxDDot(i),k1,T,XasmcParams,xAxisStatic);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uSMCx(i)) > 20*Ke1
                uSMCx(i) = 20*Ke1*sign(uSMCx(i));
            end
        end
    
        % Plant
        [xSMC(i+1),xSMCDot(i+1),xSMCDDot(i)] = plant(uSMCx(i),...
            xSMC(i),xSMCDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedSMCx(1,i+1) = round(xSMC(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedSMCx(1,i+1) = xSMC(i+1);
        end
        sensedSMCx(2,i+1) = alpha*sensedSMCx(2,i) +...
            (1 - alpha)*(sensedSMCx(1,i+1)-sensedSMCx(1,i))/T;
    
        % Y-axis
        % Errors
        eSMCy(i) = ry(i) - sensedSMCy(1,i);
        eDotSMCy(i) = ryDot(i) - sensedSMCy(2,i);
    
        % SMC
        [uSMCy(i),k2] = smc(eSMCy(i),eDotSMCy(i),sensedSMCy(2,i),...
            ryDDot(i),k2,T,YasmcParams,yAxisStatic);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uSMCy(i)) > 20*Ke2
                uSMCy(i) = 20*Ke2*sign(uSMCy(i));
            end
        end
    
        % Plant
        [ySMC(i+1),ySMCDot(i+1),ySMCDDot(i)] = plant(uSMCy(i),...
            ySMC(i),ySMCDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedSMCy(1,i+1) = round(ySMC(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedSMCy(1,i+1) = ySMC(i+1);
        end
        sensedSMCy(2,i+1) = alpha*sensedSMCy(2,i) +...
            (1 - alpha)*(sensedSMCy(1,i+1)-sensedSMCy(1,i))/T;
    end
    %% SMCU
    if summary_figs == 1 || control_method == 5
        % X-axis
        % Errors
        eSMCUx(i) = rx(i) - sensedSMCUx(1,i);
        eDotSMCUx(i) = rxDot(i) - sensedSMCUx(2,i);
    
        % SMCU
        [uSMCUx(i),k1] = smc(eSMCUx(i),eDotSMCUx(i),sensedSMCUx(2,i),...
            rxDDot(i),k1,T,XasmcParams,xAxisStatic);
    
        % Uncertainty compensation
        zSMCUx(i) = sensedSMCUx(1,i) - xRefSMCU(1,i);
        zSMCUDotx(i) = sensedSMCUx(2,i) - xRefSMCU(2,i);
        
        [nuSMCUx(i),muSMCUx(i)] = uncert(zSMCUx(i),zSMCUDotx(i),muSMCUx(i),...
            T,XuncertParams);
    
        % Total controller output
        uSMCUtotalx(i) = uSMCUx(i) + nuSMCUx(i);
    
        % Reference Model
        xRefSMCU(:,i+1) = Phi1*xRefSMCU(:,i) + Gamma1*uSMCUx(i);
        zxRefSMCU(:,i+1) = xRefSMCU(1,i+1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uSMCUtotalx(i)) > 20*Ke1
                uSMCUtotalx(i) = 20*Ke1*sign(uSMCUtotalx(i));
            end
        end
    
        % Plant
        [xSMCU(i+1),xSMCUDot(i+1),xSMCUDDot(i)] = plant(uSMCUtotalx(i),...
            xSMCU(i),xSMCUDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedSMCUx(1,i+1) = round(xSMCU(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedSMCUx(1,i+1) = xSMCU(i+1);
        end
        sensedSMCUx(2,i+1) = alpha*sensedSMCUx(2,i) +...
            (1 - alpha)*(sensedSMCUx(1,i+1)-sensedSMCUx(1,i))/T;
    
        % Y-axis
        % Errors
        eSMCUy(i) = ry(i) - sensedSMCUy(1,i);
        eDotSMCUy(i) = ryDot(i) - sensedSMCUy(2,i);
    
        % SMCU
        [uSMCUy(i),k2] = smc(eSMCUy(i),eDotSMCUy(i),sensedSMCUy(2,i),...
            ryDDot(i),k2,T,YasmcParams,yAxisStatic);
    
        % Uncertainty compensation
        zSMCUy(i) = sensedSMCUy(1,i) - yRefSMCU(1,i);
        zSMCUDoty(i) = sensedSMCUy(2,i) - yRefSMCU(2,i);
        
        [nuSMCUy(i),muSMCUy(i)] = uncert(zSMCUy(i),zSMCUDoty(i),muSMCUy(i),...
            T,YuncertParams);
    
        % Total controller output
        uSMCUtotaly(i) = uSMCUy(i) + nuSMCUy(i);
    
        % Reference Model
        yRefSMCU(:,i+1) = Phi2*yRefSMCU(:,i) + Gamma2*uSMCUy(i);
        zyRefSMCU(:,i+1) = yRefSMCU(1,i+1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uSMCUtotaly(i)) > 20*Ke2
                uSMCUtotaly(i) = 20*Ke2*sign(uSMCUtotaly(i));
            end
        end
    
        % Plant
        [ySMCU(i+1),ySMCUDot(i+1),ySMCUDDot(i)] = plant(uSMCUtotaly(i),...
            ySMCU(i),ySMCUDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedSMCUy(1,i+1) = round(ySMCU(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedSMCUy(1,i+1) = ySMCU(i+1);
        end
        sensedSMCUy(2,i+1) = alpha*sensedSMCUy(2,i) +...
            (1 - alpha)*(sensedSMCUy(1,i+1)-sensedSMCUy(1,i))/T;
    end  
    %% ASMC
    if summary_figs == 1 || control_method == 6
        % X-axis
        % Errors
        eASMCx(i) = rx(i) - sensedASMCx(1,i);
        eDotASMCx(i) = rxDot(i) - sensedASMCx(2,i);
    
        % ASMC
        [uASMCx(i),kHat1] = asmc(eASMCx(i),eDotASMCx(i),sensedASMCx(2,i),...
            rxDDot(i),kHat1,T,XasmcParams,xAxisStatic);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uASMCx(i)) > 20*Ke1
                uASMCx(i) = 20*Ke1*sign(uASMCx(i));
            end
        end
    
        % Plant
        [xASMC(i+1),xASMCDot(i+1),xASMCDDot(i)] = plant(uASMCx(i),...
            xASMC(i),xASMCDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedASMCx(1,i+1) = round(xASMC(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2  
            sensedASMCx(1,i+1) = xASMC(i+1);
        end
        sensedASMCx(2,i+1) = alpha*sensedASMCx(2,i) +...
            (1 - alpha)*(sensedASMCx(1,i+1)-sensedASMCx(1,i))/T;
    
        % Y-axis
        % Errors
        eASMCy(i) = ry(i) - sensedASMCy(1,i);
        eDotASMCy(i) = ryDot(i) - sensedASMCy(2,i);
    
        % ASMC
        [uASMCy(i),kHat2] = asmc(eASMCy(i),eDotASMCy(i),sensedASMCy(2,i),...
            ryDDot(i),kHat2,T,YasmcParams,yAxisStatic);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uASMCy(i)) > 20*Ke2
                uASMCy(i) = 20*Ke2*sign(uASMCy(i));
            end
        end
    
        % Plant
        [yASMC(i+1),yASMCDot(i+1),yASMCDDot(i)] = plant(uASMCy(i),...
            yASMC(i),yASMCDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedASMCy(1,i+1) = round(yASMC(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedASMCy(1,i+1) = yASMC(i+1);
        end
        sensedASMCy(2,i+1) = alpha*sensedASMCy(2,i) +...
            (1 - alpha)*(sensedASMCy(1,i+1)-sensedASMCy(1,i))/T;
    end
    %% ASMCU
    if summary_figs == 1 || control_method == 7
        % X-axis
        % Errors
        eASMCUx(i) = rx(i) - sensedASMCUx(1,i);
        eDotASMCUx(i) = rxDot(i) - sensedASMCUx(2,i);
    
        % ASMCU
        [uASMCUx(i),kHatU1] = asmc(eASMCUx(i),eDotASMCUx(i),sensedASMCUx(2,i),...
            rxDDot(i),kHatU1,T,XasmcParams,xAxisStatic);
    
        % Uncertainty compensation
        zASMCUx(i) = sensedASMCUx(1,i) - xRefASMCU(1,i);
        zASMCUDotx(i) = sensedASMCUx(2,i) - xRefASMCU(2,i);
        
        [nuASMCUx(i),muASMCUx(i)] = uncert(zASMCUx(i),zASMCUDotx(i),muASMCUx(i),...
            T,XuncertParams);
    
        % Total controller output
        uASMCUtotalx(i) = uASMCUx(i) + nuASMCUx(i);
    
        % Reference Model
        xRefASMCU(:,i+1) = Phi1*xRefASMCU(:,i) + Gamma1*uASMCUx(i);
        zxRefASMCU(:,i+1) = xRefASMCU(1,i+1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uASMCUtotalx(i)) > 20*Ke1
                uASMCUtotalx(i) = 20*Ke1*sign(uASMCUtotalx(i));
            end
        end
    
        % Plant
        [xASMCU(i+1),xASMCUDot(i+1),xASMCUDDot(i)] = plant(uASMCUtotalx(i),...
            xASMCU(i),xASMCUDot(i),fcutx,T,xAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedASMCUx(1,i+1) = round(xASMCU(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedASMCUx(1,i+1) = xASMCU(i+1);
        end
        sensedASMCUx(2,i+1) = alpha*sensedASMCUx(2,i) +...
            (1 - alpha)*(sensedASMCUx(1,i+1)-sensedASMCUx(1,i))/T;
    
        % Y-axis
        % Errors
        eASMCUy(i) = ry(i) - sensedASMCUy(1,i);
        eDotASMCUy(i) = ryDot(i) - sensedASMCUy(2,i);
    
        % ASMCU
        [uASMCUy(i),kHatU2] = asmc(eASMCUy(i),eDotASMCUy(i),sensedASMCUy(2,i),...
            ryDDot(i),kHatU2,T,YasmcParams,yAxisStatic);
    
        % Uncertainty compensation
        zASMCUy(i) = sensedASMCUy(1,i) - yRefASMCU(1,i);
        zASMCUDoty(i) = sensedASMCUy(2,i) - yRefASMCU(2,i);
        
        [nuASMCUy(i),muASMCUy(i)] = uncert(zASMCUy(i),zASMCUDoty(i),muASMCUy(i),...
            T,YuncertParams);
    
        % Total controller output
        uASMCUtotaly(i) = uASMCUy(i) + nuASMCUy(i);
    
        % Reference Model
        yRefASMCU(:,i+1) = Phi2*yRefASMCU(:,i) + Gamma2*uASMCUy(i);
        zyRefASMCU(:,i+1) = yRefASMCU(1,i+1);
    
        % Actuator saturation
        if sat_type == 1
            if abs(uASMCUtotaly(i)) > 20*Ke2
                uASMCUtotaly(i) = 20*Ke2*sign(uASMCUtotaly(i));
            end
        end
    
        % Plant
        [yASMCU(i+1),yASMCUDot(i+1),yASMCUDDot(i)] = plant(uASMCUtotaly(i),...
            yASMCU(i),yASMCUDot(i),fcuty,T,yAxisParams,fric_type);
    
        % Sensed position & velocity
        if noise_type == 1
            sensedASMCUy(1,i+1) = round(yASMCU(i+1)*encRes1,11)/encRes1;
        elseif noise_type == 2
            sensedASMCUy(1,i+1) = yASMCU(i+1);
        end
        sensedASMCUy(2,i+1) = alpha*sensedASMCUy(2,i) +...
            (1 - alpha)*(sensedASMCUy(1,i+1)-sensedASMCUy(1,i))/T;
    end
end

%% Contour Errors
ecPID = sqrt(ePIDx.^2 + ePIDy.^2);
ecPPI = sqrt(ePPIx.^2 + ePPIy.^2);
ecASMC = sqrt(eASMCx.^2 + eASMCy.^2);
ecSMC = sqrt(eSMCx.^2 + eSMCy.^2);
ecASMCU = sqrt(eASMCUx.^2 + eASMCUy.^2);
ecSMCU = sqrt(eSMCUx.^2 + eSMCUy.^2);
ecZPET = sqrt(eZPETx.^2 + eZPETy.^2);

%% Assemble results
results.config = config;
results.time = t;
results.reference.x = rx;
results.reference.y = ry;
results.units.position = 'm';
results.units.error = 'm';
results.units.input = 'A';

controllerNames = selectedControllers(config.controller);
for iController = 1:numel(controllerNames)
    controllerName = controllerNames(iController);
    fieldName = char(controllerName);

    switch controllerName
        case "PID"
            positionX = xPID; positionY = yPID;
            errorX = ePIDx; errorY = ePIDy;
            inputX = uPIDx; inputY = uPIDy;
            contourError = ecPID;
        case "PPI"
            positionX = xPPI; positionY = yPPI;
            errorX = ePPIx; errorY = ePPIy;
            inputX = uPPIx; inputY = uPPIy;
            contourError = ecPPI;
        case "ZPET"
            positionX = xZPET; positionY = yZPET;
            errorX = eZPETx; errorY = eZPETy;
            inputX = uDx + uZPETx; inputY = uDy + uZPETy;
            contourError = ecZPET;
        case "SMC"
            positionX = xSMC; positionY = ySMC;
            errorX = eSMCx; errorY = eSMCy;
            inputX = uSMCx; inputY = uSMCy;
            contourError = ecSMC;
        case "SMCU"
            positionX = xSMCU; positionY = ySMCU;
            errorX = eSMCUx; errorY = eSMCUy;
            inputX = uSMCUtotalx; inputY = uSMCUtotaly;
            contourError = ecSMCU;
        case "ASMC"
            positionX = xASMC; positionY = yASMC;
            errorX = eASMCx; errorY = eASMCy;
            inputX = uASMCx; inputY = uASMCy;
            contourError = ecASMC;
        case "ASMCU"
            positionX = xASMCU; positionY = yASMCU;
            errorX = eASMCUx; errorY = eASMCUy;
            inputX = uASMCUtotalx; inputY = uASMCUtotaly;
            contourError = ecASMCU;
    end

    results.position.x.(fieldName) = positionX;
    results.position.y.(fieldName) = positionY;
    results.error.x.(fieldName) = errorX;
    results.error.y.(fieldName) = errorY;
    results.error.contour.(fieldName) = contourError;
    results.input.x.(fieldName) = inputX / Ke1;
    results.input.y.(fieldName) = inputY / Ke2;
    results.metrics.(fieldName) = computePerformanceMetrics(contourError, inputX, inputY, Ke1, Ke2);
end

end

function config = validateConfig(config)
defaults = defaultConfig();
defaultFields = fieldnames(defaults);
for iField = 1:numel(defaultFields)
    fieldName = defaultFields{iField};
    if ~isfield(config, fieldName)
        config.(fieldName) = defaults.(fieldName);
    end
end

config.controller = normalizeOption(config.controller, ...
    ["PID","PPI","P-PI","ZPET","SMC","SMCU","ASMC","ASMCU","ALL"], 'controller');
if config.controller == "P-PI"
    config.controller = "PPI";
end

config.trajectory = normalizeOption(config.trajectory, ["SHARP","CIRCLE"], 'trajectory');
config.modelCase = normalizeOption(config.modelCase, ...
    ["NOMINAL","PERFECT","UNDERESTIMATE","OVERESTIMATE"], 'modelCase');
if config.modelCase == "PERFECT"
    config.modelCase = "NOMINAL";
end
config.friction = normalizeOption(config.friction, ["VISCOUS","COULOMB","STRIBECK"], 'friction');

config.noise = logicalScalar(config.noise, 'noise');
config.disturbance = logicalScalar(config.disturbance, 'disturbance');
config.saturation = logicalScalar(config.saturation, 'saturation');
config.saveFigures = logicalScalar(config.saveFigures, 'saveFigures');

if ~isnumeric(config.randomSeed) || ~isscalar(config.randomSeed)
    error('runFeedDriveSimulation:InvalidConfig', 'config.randomSeed must be a numeric scalar.');
end

if ~isTextScalar(config.outputDir)
    error('runFeedDriveSimulation:InvalidConfig', 'config.outputDir must be a character vector or string scalar.');
end
config.outputDir = char(config.outputDir);
end

function value = normalizeOption(value, validValues, fieldName)
if ~isTextScalar(value)
    error('runFeedDriveSimulation:InvalidConfig', 'config.%s must be a character vector or string scalar.', fieldName);
end

value = upper(string(value));
if ~any(value == validValues)
    error('runFeedDriveSimulation:InvalidConfig', ...
        'Invalid config.%s "%s". Valid values are: %s.', fieldName, char(value), char(strjoin(validValues, ', ')));
end
end

function tf = isTextScalar(value)
tf = ischar(value) || (isstring(value) && isscalar(value));
end

function value = logicalScalar(value, fieldName)
if ~(islogical(value) || isnumeric(value)) || ~isscalar(value)
    error('runFeedDriveSimulation:InvalidConfig', 'config.%s must be a logical scalar.', fieldName);
end
value = logical(value);
end

function [summary_figs, control_method] = controllerFlag(controller)
controllerNames = ["PID","PPI","ZPET","SMC","SMCU","ASMC","ASMCU"];
if controller == "ALL"
    summary_figs = 1;
    control_method = NaN;
    return
end

summary_figs = 2;
control_method = find(controllerNames == controller, 1);
end

function controllerNames = selectedControllers(controller)
allControllers = ["PID","PPI","ZPET","SMC","SMCU","ASMC","ASMCU"];
if upper(string(controller)) == "ALL"
    controllerNames = allControllers;
else
    controllerNames = upper(string(controller));
    if controllerNames == "P-PI"
        controllerNames = "PPI";
    end
end
end

function flag = booleanFlag(value)
if value
    flag = 1;
else
    flag = 2;
end
end

function [position, velocity, acceleration, sensedState] = initializeControllerState(...
    position, velocity, acceleration, sensedState, reference, referenceVelocity, referenceAcceleration)
initialSamples = requiredInitialSamples(reference, referenceVelocity, referenceAcceleration);
position(initialSamples) = reference(initialSamples);
velocity(initialSamples) = referenceVelocity(initialSamples);
acceleration(initialSamples) = referenceAcceleration(initialSamples);
sensedState(:,initialSamples) = [reference(initialSamples); referenceVelocity(initialSamples)];
end

function [referenceState, sensedReference] = initializeReferenceState(...
    referenceState, sensedReference, reference, referenceVelocity)
initialSamples = requiredInitialSamples(reference, referenceVelocity);
referenceState(:,initialSamples) = [reference(initialSamples); referenceVelocity(initialSamples)];
sensedReference(initialSamples) = reference(initialSamples);
end

function initialSamples = requiredInitialSamples(varargin)
initialSamples = 1:3;
for signalIndex = 1:nargin
    if numel(varargin{signalIndex}) < initialSamples(end)
        error('runFeedDriveSimulation:InvalidReference', ...
            'Reference trajectories must contain at least %d samples.', initialSamples(end));
    end
end
end

function model_type = modelFlag(modelCase)
switch modelCase
    case "NOMINAL"
        model_type = 1;
    case "UNDERESTIMATE"
        model_type = 2;
    case "OVERESTIMATE"
        model_type = 3;
end
end

function fric_type = frictionFlag(friction)
switch friction
    case "VISCOUS"
        fric_type = 1;
    case "COULOMB"
        fric_type = 2;
    case "STRIBECK"
        fric_type = 3;
end
end
