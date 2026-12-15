function [h, v, b, state, chute, apoRaw] = flight_computer(baro, acc, q, fc, reset)
%FLIGHT_COMPUTER One 100 Hz step of the avionics logic (added Dec 2026).
%   Used by both rocket_flight_sim.m and the Simulink model, so the logic
%   is identical. Inputs: BMP390 altitude [m], ICM-20948 specific force
%   along the rocket axis [m/s^2], MS4525DO dynamic pressure [Pa].
%   State: 1 PAD, 2 BOOST, 3 COAST, 4 DROGUE, 5 MAIN, 6 LANDED.
%   chute: 0 none, 1 drogue fired, 2 main fired.
persistent x P st t tState nLaunch nNeg nLand rawMax rawCnt rawDone
if isempty(x) || (nargin > 4 && reset)
    x = [0; 0; 0];  P = fc.P0;  st = 1;  t = 0;  tState = 0;
    nLaunch = 0;  nNeg = 0;  nLand = 0;  rawMax = -1e9;  rawCnt = 0;  rawDone = false;
end
Ts = fc.Ts;  g0 = fc.g0;  t = t + Ts;

% ---- Kalman filter, state [altitude; vertical speed; accel offset] ----
u = acc - g0;                                   % accelerometer minus gravity
F = [1 Ts -0.5*Ts^2; 0 1 -Ts; 0 0 1];  B = [0.5*Ts^2; Ts; 0];
x = F*x + B*u;   P = F*P*F' + fc.Q;
H = [1 0 0];  K = P*H'/(H*P*H' + fc.Rb);       % BMP390 altitude update
x = x + K*(baro - H*x);  P = (eye(3) - K*H)*P;
% MS4525DO pitot update: only while climbing and inside the sensor's range
if (st == 2 || st == 3) && q > 50 && q < 0.95*fc.q_max
    rho = 1.225*(1 - 2.25577e-5*max(x(1), 0))^4.2559;   % ISA density at estimated altitude
    vm  = pitot_speed(q, x(1));                 % compressible inversion of the pitot reading
    Rv  = (fc.q_sd/(rho*vm))^2;                 % speed noise from pressure noise
    H = [0 1 0];  K = P*H'/(H*P*H' + Rv);
    x = x + K*(vm - H*x);  P = (eye(3) - K*H)*P;
end

% ---- raw-barometer apogee detector, for comparison only ----
apoRaw = 0;
if (st == 3 || st == 4) && ~rawDone
    rawMax = max(rawMax, baro);
    if baro < rawMax - 1, rawCnt = rawCnt + 1; else, rawCnt = 0; end
    if rawCnt >= 10, rawDone = true; end
end
if rawDone, apoRaw = 1; end

% ---- flight state machine ----
switch st
    case 1   % PAD: launch = more than 3 g for 50 ms
        if acc > 3*g0, nLaunch = nLaunch + 1; else, nLaunch = 0; end
        if nLaunch >= 5, st = 2; tState = t; end
    case 2   % BOOST: burnout = acceleration reading below 0.5 g
        if acc < 0.5*g0 && t - tState > 0.3, st = 3; end
    case 3   % COAST: apogee = filtered speed below zero for 50 ms
        if x(2) < 0, nNeg = nNeg + 1; else, nNeg = 0; end
        if nNeg >= 5, st = 4; end
    case 4   % DROGUE: main at the set altitude
        if x(1) < fc.main_h, st = 5; end
    case 5   % MAIN: landed = still and near the ground for 2 s
        if abs(x(2)) < 1 && x(1) < 5, nLand = nLand + 1; else, nLand = 0; end
        if nLand >= 200, st = 6; end
end
h = x(1);  v = x(2);  b = x(3);  state = st;
chute = 0;  if st >= 4, chute = 1; end;  if st >= 5, chute = 2; end
end
