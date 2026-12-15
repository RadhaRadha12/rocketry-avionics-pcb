%% Build rocket_model.slx programmatically (added Dec 2026)
% 1-D flight + the avionics board's sensors (BMP390, ICM-20948, MS4525DO)
% + the Teensy 4.1 flight software (flight_computer.m, shared with the
% MATLAB script so the logic is identical). Run once, then run_rocket_model.
mdl  = 'rocket_model';
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fullfile(here, [mdl '.slx']), 'file'), delete(fullfile(here, [mdl '.slx'])); end
new_system(mdl);  open_system(mdl);
set_param(mdl, 'PreLoadFcn', 'addpath(fullfile(fileparts(get_param(bdroot,''FileName'')), ''..'')); rocket_params;', ...
    'InitFcn', 'rocket_params;', 'StopTime', '200', 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', '1e-3', 'ReturnWorkspaceOutputs', 'on');
evalin('base', 'rocket_params');

%% --- Motor: thrust and mass ---
add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [30 50 60 80]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [mdl '/Thrust curve'], 'Position', [110 30 180 80], ...
    'Table', 'mot.F', 'BreakpointsForDimension1', 'mot.t', 'ExtrapMethod', 'Clip');
add_block('simulink/Lookup Tables/1-D Lookup Table', [mdl '/Impulse delivered'], 'Position', [110 110 180 160], ...
    'Table', 'mot.J', 'BreakpointsForDimension1', 'mot.Jt', 'ExtrapMethod', 'Clip');
add_block('simulink/User-Defined Functions/Fcn', [mdl '/Mass'], 'Position', [220 120 360 150], ...
    'Expr', 'r.m_dry + r.m_prop*(1 - u/mot.I)');
add_line(mdl, 'Clock/1', 'Thrust curve/1', 'autorouting', 'smart');
add_line(mdl, 'Clock/1', 'Impulse delivered/1', 'autorouting', 'smart');
add_line(mdl, 'Impulse delivered/1', 'Mass/1');

%% --- 1-D flight dynamics ---
add_mfb(mdl, 'Flight dynamics', [ ...
'function a = dynamics(T, m, h, v, chute, r, drogue, main, g0)' newline ...
'% m*a = T - 0.5*rho(h)*CdA*v*|v| - m*g, parachutes add drag area.' newline ...
'rho = 1.225*(1 - 2.25577e-5*max(h,0))^4.2559;     % ISA density' newline ...
'CdA = r.Cd*r.A;' newline ...
'if chute >= 1, CdA = CdA + drogue.CdA; end' newline ...
'if chute >= 2, CdA = CdA + main.CdA; end' newline ...
'a = (T - 0.5*rho*CdA*v*abs(v))/m - g0;' newline ...
'if h <= 0 && v <= 0' newline ...
'    a = max(a, -v/0.01);   % ground: holds the rocket on the pad, stops it on landing' newline ...
'end' newline], [420 40 580 170], {'r', 'drogue', 'main', 'g0'});
add_block('simulink/Continuous/Integrator', [mdl '/v'], 'Position', [640 90 670 120]);
add_block('simulink/Continuous/Integrator', [mdl '/h'], 'LimitOutput', 'on', 'LowerSaturationLimit', '0', ...
    'UpperSaturationLimit', 'inf', 'Position', [720 90 750 120]);
add_line(mdl, 'Thrust curve/1', 'Flight dynamics/1', 'autorouting', 'smart');
add_line(mdl, 'Mass/1', 'Flight dynamics/2', 'autorouting', 'smart');
add_line(mdl, 'Flight dynamics/1', 'v/1');
add_line(mdl, 'v/1', 'h/1');
add_line(mdl, 'h/1', 'Flight dynamics/3', 'autorouting', 'smart');
add_line(mdl, 'v/1', 'Flight dynamics/4', 'autorouting', 'smart');

%% --- Sensors on the avionics board ---
% U2 BMP390: altitude + noise
add_block('simulink/Sources/Random Number', [mdl '/BMP390 noise'], 'Variance', 'sens.baro_sd^2', 'Seed', '11', ...
    'SampleTime', 'sens.Ts', 'Position', [720 200 760 230]);
add_block('simulink/Math Operations/Sum', [mdl '/BMP390 altitude'], 'Inputs', '++', 'Position', [820 180 840 220]);
add_line(mdl, 'h/1', 'BMP390 altitude/1', 'autorouting', 'smart');
add_line(mdl, 'BMP390 noise/1', 'BMP390 altitude/2', 'autorouting', 'smart');
% U3 ICM-20948: specific force a + g + offset + noise, +/-16 g
add_block('simulink/Sources/Random Number', [mdl '/ICM-20948 noise'], 'Variance', 'sens.acc_sd^2', 'Seed', '12', ...
    'SampleTime', 'sens.Ts', 'Position', [720 280 760 310]);
add_block('simulink/Sources/Constant', [mdl '/g + offset'], 'Value', 'g0 + sens.acc_bias', 'Position', [720 330 780 350]);
add_block('simulink/Math Operations/Sum', [mdl '/ICM-20948 sum'], 'Inputs', '+++', 'Position', [820 270 840 330]);
add_block('simulink/Discontinuities/Saturation', [mdl '/+-16 g range'], 'UpperLimit', 'sens.acc_range', ...
    'LowerLimit', '-sens.acc_range', 'Position', [870 285 910 315]);
add_line(mdl, 'Flight dynamics/1', 'ICM-20948 sum/1', 'autorouting', 'smart');
add_line(mdl, 'ICM-20948 noise/1', 'ICM-20948 sum/2', 'autorouting', 'smart');
add_line(mdl, 'g + offset/1', 'ICM-20948 sum/3', 'autorouting', 'smart');
add_line(mdl, 'ICM-20948 sum/1', '+-16 g range/1');
% U1 MS4525DO: pitot pressure (total - static) from the nose pitot, 1 psi range
add_mfb(mdl, 'Pitot pressure', [ ...
'function dp = pitot(hv)' newline ...
'% Total minus static pressure at the nose pitot, subsonic compressible' newline ...
'% formula (code in pitot_dp.m, shared with the script).' newline ...
'dp = pitot_dp(hv(1), hv(2));' newline], [820 375 980 415], {});
add_block('simulink/Signal Routing/Mux', [mdl '/hv'], 'Inputs', '2', 'Position', [780 375 785 415]);
add_block('simulink/Sources/Random Number', [mdl '/MS4525DO noise'], 'Variance', 'sens.q_sd^2', 'Seed', '13', ...
    'SampleTime', 'sens.Ts', 'Position', [870 430 910 460]);
add_block('simulink/Math Operations/Sum', [mdl '/MS4525DO sum'], 'Inputs', '++', 'Position', [1010 390 1030 430]);
add_block('simulink/Discontinuities/Saturation', [mdl '/1 psi range'], 'UpperLimit', 'sens.q_max', 'LowerLimit', '0', ...
    'Position', [1060 395 1100 425]);
add_line(mdl, 'h/1', 'hv/1', 'autorouting', 'smart');
add_line(mdl, 'v/1', 'hv/2', 'autorouting', 'smart');
add_line(mdl, 'hv/1', 'Pitot pressure/1');
add_line(mdl, 'Pitot pressure/1', 'MS4525DO sum/1', 'autorouting', 'smart');
add_line(mdl, 'MS4525DO noise/1', 'MS4525DO sum/2', 'autorouting', 'smart');
add_line(mdl, 'MS4525DO sum/1', '1 psi range/1');

%% --- U5 Teensy 4.1: flight software at 100 Hz ---
names = {'BMP390 altitude', '+-16 g range', '1 psi range'};
for k = 1:3
    zb = sprintf('I2C sample %d', k);
    add_block('simulink/Discrete/Zero-Order Hold', [mdl '/' zb], 'SampleTime', 'sens.Ts', ...
        'Position', [1150 180+90*(k-1) 1190 210+90*(k-1)]);
    add_line(mdl, [names{k} '/1'], [zb '/1'], 'autorouting', 'smart');
end
add_mfb(mdl, 'Teensy 4.1 flight computer', [ ...
'function [h, v, b, state, chute, apoRaw] = fcblk(baro, acc, q, fc)' newline ...
'% Kalman filter [h, v, accel offset] + flight state machine.' newline ...
'% The code is in flight_computer.m, shared with rocket_flight_sim.m.' newline ...
'[h, v, b, state, chute, apoRaw] = flight_computer(baro, acc, q, fc);' newline], [1250 180 1430 400], {'fc'});
for k = 1:3
    add_line(mdl, sprintf('I2C sample %d/1', k), sprintf('Teensy 4.1 flight computer/%d', k));
end
% parachute command reaches the airframe one cycle later (pyro firing)
add_block('simulink/Discrete/Unit Delay', [mdl '/Pyro channel'], 'SampleTime', 'sens.Ts', 'Position', [1480 520 1520 550]);
add_line(mdl, 'Teensy 4.1 flight computer/5', 'Pyro channel/1', 'autorouting', 'smart');
add_line(mdl, 'Pyro channel/1', 'Flight dynamics/5', 'autorouting', 'smart');
% stop the run when the board reports LANDED
add_block('simulink/Logic and Bit Operations/Compare To Constant', [mdl '/LANDED?'], 'relop', '==', 'const', '6', ...
    'Position', [1500 420 1560 450]);
add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], 'Position', [1600 420 1630 450]);
add_line(mdl, 'Teensy 4.1 flight computer/4', 'LANDED?/1', 'autorouting', 'smart');
add_line(mdl, 'LANDED?/1', 'Stop/1');

%% --- Logging ---
sigs = {'h','h/1'; 'v','v/1'; 'a','Flight dynamics/1'; 'baro','I2C sample 1/1'; 'acc','I2C sample 2/1'; ...
        'q','I2C sample 3/1'; 'h_kf','Teensy 4.1 flight computer/1'; 'v_kf','Teensy 4.1 flight computer/2'; ...
        'b_kf','Teensy 4.1 flight computer/3'; 'state','Teensy 4.1 flight computer/4'; ...
        'chute','Teensy 4.1 flight computer/5'; 'apoRaw','Teensy 4.1 flight computer/6'};
for k = 1:size(sigs,1)
    b = [mdl '/log_' sigs{k,1}];
    add_block('simulink/Sinks/To Workspace', b, 'VariableName', sigs{k,1}, 'SaveFormat', 'Timeseries', ...
        'Position', [1700 20+50*k 1760 40+50*k]);
    add_line(mdl, sigs{k,2}, ['log_' sigs{k,1} '/1'], 'autorouting', 'smart');
end
a = Simulink.Annotation([mdl '/Rocket avionics: flight, sensors and flight software (added Dec 2026, not part of the original project)']);
a.Position = [30 600 700 620];
save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Saved %s\n', fullfile(here, [mdl '.slx']));

function add_mfb(mdl, name, code, pos, params)
    blk = [mdl '/' name];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
    ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = code;
    for k = 1:numel(params)
        d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
        d.Scope = 'Parameter';
    end
end
