%% Rocketry avionics: flight, sensor and recovery-logic simulation (added Dec 2026)
% -------------------------------------------------------------------------
% Simulation written in December 2026 as a follow-up to the avionics PCB
% project. It is NOT part of the original competition project files.
%
% What it does
%   1. Simulates a 1-D vertical flight: motor burn, coast, apogee,
%      drogue descent, main parachute, landing.
%   2. Generates the readings the flight computer would see from the
%      BMP390 barometer, ICM-20948 accelerometer and MS4525DO pitot sensor.
%   3. Runs the on-board logic at 100 Hz, as it would run on the Teensy 4.1:
%      a Kalman filter fuses altitude, acceleration and airspeed, and a state
%      machine detects launch, burnout, apogee (fires drogue) and the
%      main-deploy altitude.
%   4. Compares apogee detection from the Kalman filter with detection from
%      raw barometer readings.
%
% The rocket, motor and parachute values are typical assumptions for a
% small competition rocket, not measured data. They are in rocket_params.m;
% the on-board logic is in flight_computer.m (also used by the Simulink model).
%
% Run:  rocket_flight_sim      (plots are also saved to ./results)
% -------------------------------------------------------------------------
if ~exist('SHOW_FIGS', 'var'), SHOW_FIGS = true; end
clearvars -except SHOW_FIGS
here   = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
rng(7);

%% 1-2. Rocket, motor, recovery and sensor values (shared with the Simulink model)
rocket_params;
acc_bias = sens.acc_bias;

%% 3. Truth simulation (1 kHz) with the flight computer in the loop (100 Hz)
dt = 0.001;  Tmax = 200;  N = round(Tmax/dt);
h = zeros(N,1); v = h; a = h; t = (0:N-1)'*dt;
chute = 0;  deploy_drogue_t = NaN;  deploy_main_t = NaN;  apo_kf_t = NaN;  apo_raw_t = NaN;
clear flight_computer;                       % reset its internal state
nS = floor(N/10);
L = struct('t',zeros(nS,1),'baro',zeros(nS,1),'acc',zeros(nS,1),'q',zeros(nS,1), ...
           'h_kf',zeros(nS,1),'v_kf',zeros(nS,1),'b_kf',zeros(nS,1),'state',zeros(nS,1));
states = {'PAD','BOOST','COAST','DROGUE','MAIN','LANDED'};
j = 0;  st = 1;
for k = 1:N-1
    tk = t(k);
    F  = 0;  if tk < mot.tb, F = interp1(mot.t, mot.F, tk); end
    m  = r.m_dry + r.m_prop*(1 - interp1(mot.Jt, mot.J, min(tk, mot.tb))/mot.I);  % mass ~ impulse delivered
    rho = 1.225*(1 - 2.25577e-5*h(k))^4.2559;                                  % ISA density
    CdA = r.Cd*r.A + (chute >= 1)*drogue.CdA + (chute >= 2)*main.CdA;
    a(k) = (F - 0.5*rho*CdA*v(k)*abs(v(k)))/m - g0;
    if h(k) <= 0 && v(k) <= 0 && a(k) <= 0, a(k) = 0; v(k) = 0; end         % on the ground
    v(k+1) = v(k) + a(k)*dt;
    h(k+1) = max(h(k) + v(k)*dt, 0);
    if h(k+1) == 0, v(k+1) = max(v(k+1), 0); end

    if mod(k-1, 10) == 0                     % ---- flight computer, 100 Hz ----
        j = j + 1;
        baro = h(k) + sens.baro_sd*randn;                                       % BMP390
        acc  = min(max(a(k) + g0 + sens.acc_bias + sens.acc_sd*randn, -sens.acc_range), sens.acc_range);  % ICM-20948
        q    = min(max(pitot_dp(h(k), v(k)) + sens.q_sd*randn, 0), sens.q_max);  % MS4525DO (pitot faces up, compressible)
        [hk, vk, bk, st, chuteCmd, apoRaw] = flight_computer(baro, acc, q, fc);
        if chuteCmd >= 1 && isnan(deploy_drogue_t), deploy_drogue_t = tk; apo_kf_t = tk; end
        if chuteCmd >= 2 && isnan(deploy_main_t),   deploy_main_t = tk; end
        if apoRaw && isnan(apo_raw_t), apo_raw_t = tk; end
        chute = chuteCmd;                    % takes effect from the next step
        L.t(j) = tk; L.baro(j) = baro; L.acc(j) = acc; L.q(j) = q;
        L.h_kf(j) = hk; L.v_kf(j) = vk; L.b_kf(j) = bk; L.state(j) = st;
    end
    if st == 6, break; end
end
kend = k;  t = t(1:kend); h = h(1:kend); v = v(1:kend); a = a(1:kend);
f = fieldnames(L); for i = 1:numel(f), L.(f{i}) = L.(f{i})(1:j); end

%% 4. Results
[h_apo, kapo] = max(h);  t_apo = t(kapo);
fprintf('\n--- Rocket flight simulation results ---\n');
fprintf('Motor total impulse     : %.0f N s\n', mot.I);
fprintf('Max velocity            : %.0f m/s (Mach %.2f)\n', max(v), max(v)/340);
fprintf('Max acceleration        : %.1f g\n', max(a)/g0);
fprintf('True apogee             : %.0f m AGL at %.2f s\n', h_apo, t_apo);
fprintf('Apogee detected (KF)    : %.2f s  -> %+.2f s after true apogee\n', apo_kf_t, apo_kf_t - t_apo);
fprintf('Apogee detected (raw)   : %.2f s  -> %+.2f s after true apogee\n', apo_raw_t, apo_raw_t - t_apo);
fprintf('Main deploy (KF)        : %.1f s at true altitude %.0f m\n', deploy_main_t, interp1(t, h, deploy_main_t));
vd = -interp1(t, v, deploy_main_t - 1); vm = -v(find(h > 1, 1, 'last'));
fprintf('Descent rate on drogue  : %.1f m/s, on main: %.1f m/s\n', vd, vm);
fprintf('Flight time             : %.0f s\n', t(find(h > 0.5, 1, 'last')));
fprintf('Accel bias              : true %.3f, KF estimate during descent %.3f m/s^2\n', acc_bias, mean(L.b_kf(L.state == 4 | L.state == 5)));
fprintf('MS4525DO (1 psi) at full scale for %.1f s of the climb (above %.0f m/s at sea level)\n', sum(L.q >= 0.999*sens.q_max)*sens.Ts, pitot_speed(sens.q_max, 0));

%% 5. Plots
vis = 'on'; if ~SHOW_FIGS, vis = 'off'; end
f1 = figure('Color','w','Visible',vis,'Position',[100 100 900 750]); set_light(f1);
tiledlayout(f1, 3, 1, 'TileSpacing','compact');
nexttile; plot(L.t, L.baro, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3); hold on;
plot(t, h, 'k', 'LineWidth', 1.3); plot(L.t, L.h_kf, 'b--', 'LineWidth', 1.1);
xline(deploy_drogue_t, 'r', 'Drogue'); xline(deploy_main_t, 'm', 'Main');
ylabel('Altitude AGL (m)'); legend('BMP390 reading', 'True', 'Kalman filter', 'Location','northeast'); grid on;
title('1-D flight with on-board sensor fusion and recovery logic');
nexttile; plot(t, v, 'k', L.t, L.v_kf, 'b--', 'LineWidth', 1.1); ylabel('Velocity (m/s)'); grid on;
legend('True', 'Kalman filter');
nexttile; plot(L.t, L.state, 'LineWidth', 1.5); yticks(1:6); yticklabels(states); ylim([0.5 6.5]);
xlabel('Time (s)'); ylabel('Flight state'); grid on;
exportgraphics(f1, fullfile(outDir, 'rocket_flight.png'), 'Resolution', 150);

f2 = figure('Color','w','Visible',vis,'Position',[150 150 800 420]); set_light(f2);
win = L.t > t_apo - 4 & L.t < t_apo + 4;  tw = t > t_apo - 4 & t < t_apo + 4;
plot(L.t(win), L.baro(win), '.', 'Color', [0.6 0.6 0.6]); hold on;
plot(t(tw), h(tw), 'k', 'LineWidth', 1.4); plot(L.t(win), L.h_kf(win), 'b--', 'LineWidth', 1.2);
xline(t_apo, 'k:', 'True apogee', 'LabelHorizontalAlignment', 'left'); xline(apo_kf_t, 'b', 'KF detects');
if ~isnan(apo_raw_t), xline(apo_raw_t, 'r', 'Raw baro detects'); end
xlabel('Time (s)'); ylabel('Altitude AGL (m)'); grid on;
legend('BMP390 reading', 'True', 'Kalman filter', 'Location','south');
title('Apogee detection: Kalman filter vs raw barometer');
exportgraphics(f2, fullfile(outDir, 'rocket_apogee_detection.png'), 'Resolution', 150);

%% ---------------------------------------------------------------------
function set_light(f)
% Force a light figure theme (MATLAB R2025a+ may default to dark mode).
    try, theme(f, 'light'); catch, end
end
