%% Parameters shared by rocket_flight_sim.m and simulink/rocket_model.slx (added Dec 2026)
% Rocket, motor and parachutes are assumed values (no flight data).
% Sensors follow the parts on the avionics schematic: U2/U8 BMP390,
% U3 ICM-20948, U1 MS4525DO, read by U5 Teensy 4.1.
g0 = 9.80665;

%% Rocket, motor, recovery (assumed)
r.m_dry  = 3.2;   r.m_prop = 0.55;   r.d = 0.080;   r.Cd = 0.55;   r.A = pi*r.d^2/4;
mot.t = [0   0.05 0.2  1.0  1.8  2.3  2.5];       % J-class-like thrust curve
mot.F = [0   520  470  420  360  120  0  ];
mot.tb = mot.t(end);  mot.I = trapz(mot.t, mot.F);
mot.Jt = linspace(0, mot.tb, 251);                  % impulse delivered so far, J(t)
mot.J  = cumtrapz(mot.Jt, interp1(mot.t, mot.F, mot.Jt));
drogue.CdA = 0.8*pi*0.45^2/4;   main.CdA = 1.5*pi*1.20^2/4;   main.h = 300;

%% Sensors
sens.Ts        = 0.01;          % Teensy loop, 100 Hz (assumed)
sens.baro_sd   = 0.40;          % BMP390 altitude noise [m]
sens.acc_sd    = 0.06*g0;       % ICM-20948 noise [m/s^2] (assumed)
sens.acc_bias  = 0.04*g0;       % ICM-20948 offset [m/s^2] (assumed)
sens.acc_range = 16*g0;         % ICM-20948 +/-16 g (datasheet)
sens.q_max     = 6894.76;       % MS4525DO 1 psi range [Pa] (assumed range variant)
sens.q_sd      = 0.0025*sens.q_max;   % ~0.25 % of full scale

%% Flight computer settings (used by flight_computer.m)
fc.Ts = sens.Ts;  fc.g0 = g0;  fc.main_h = main.h;
Gq = [0.5*fc.Ts^2; fc.Ts];
fc.Q  = blkdiag(Gq*Gq'*(sens.acc_sd^2 + 1.0^2), (1e-3*g0)^2*fc.Ts);
fc.Rb = sens.baro_sd^2;
fc.P0 = diag([1, 0.1, (0.1*g0)^2]);
fc.q_max = sens.q_max;  fc.q_sd = sens.q_sd;
