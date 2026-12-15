%% Rocketry avionics: flight, sensor and recovery-logic simulation (added Dec 2026)
% -------------------------------------------------------------------------
% Simulation written in December 2026 as a follow-up to the avionics PCB
% project. It is NOT part of the original competition project files.
%
% What it does
%   1. Simulates a 1-D vertical flight: motor burn, coast, apogee,
%      drogue descent, main parachute, landing.
%   2. Generates the readings the flight computer would see from the
%      BMP390 barometer and the ICM-20948 accelerometer (noise + bias).
%   3. Runs the on-board logic at 100 Hz, as it would run on the Teensy 4.1:
%      a Kalman filter fuses baro altitude and acceleration, and a state
%      machine detects launch, burnout, apogee (fires drogue) and the
%      main-deploy altitude.
%   4. Compares apogee detection from the Kalman filter with detection from
%      raw barometer readings.
%
% The rocket, motor and parachute values are typical assumptions for a
% small competition rocket, not measured data. Change them below.
%
% Run:  rocket_flight_sim      (plots are also saved to ./results)
% -------------------------------------------------------------------------
if ~exist('SHOW_FIGS', 'var'), SHOW_FIGS = true; end
clearvars -except SHOW_FIGS
here   = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
rng(7);

%% 1. Rocket, motor and recovery (assumed values)
r.m_dry   = 3.2;            % dry mass incl. avionics [kg]
r.m_prop  = 0.55;           % propellant mass [kg]
r.d       = 0.080;          % body diameter [m]
r.Cd      = 0.55;           % body drag coefficient
r.A       = pi*r.d^2/4;
% Motor: simple J-class-like thrust curve (time [s], thrust [N]), ~900 N s
mot.t = [0   0.05 0.2  1.0  1.8  2.3  2.5];
mot.F = [0   520  470  420  360  120  0  ];
mot.tb = mot.t(end);
mot.I  = trapz(mot.t, mot.F);
drogue.CdA = 0.8 * pi*0.45^2/4;   % 45 cm drogue
main.CdA   = 1.5 * pi*1.20^2/4;   % 1.2 m main
main.h     = 300;                 % main deploy altitude AGL [m]
g0 = 9.80665;

%% 2. Sensors (assumed noise levels, close to datasheet typicals)
Ts        = 0.01;           % flight-computer loop: 100 Hz
baro_sd   = 0.40;           % BMP390 altitude noise [m, 1 sigma]
acc_sd    = 0.06*g0;        % accelerometer noise [m/s^2]
acc_bias  = 0.04*g0;        % accelerometer bias [m/s^2]
acc_range = 16*g0;          % ICM-20948 +/-16 g range

%% 3. Truth simulation (1 kHz)
dt = 0.001;  Tmax = 200;
N  = round(Tmax/dt);
h = zeros(N,1); v = h; a = h; t = (0:N-1)'*dt;
chute = 0;                  % 0 none, 1 drogue, 2 main
deploy_drogue_t = NaN;  deploy_main_t = NaN;   % set by flight logic below
landed_k = N;
% the truth loop is coupled to the on-board logic (it fires the chutes),
% so both run together; sensors and logic run every 10th step.
% Kalman filter state: [altitude; vertical speed; accelerometer bias]
kf.x = [0; 0; 0];  kf.P = diag([1, 0.1, (0.1*g0)^2]);
Gq = [0.5*Ts^2; Ts];                                  % how accel noise enters h, v
Q  = blkdiag(Gq*Gq' * (acc_sd^2 + 1.0^2), (1e-3*g0)^2*Ts);   % accel noise + unmodelled jerk; slow bias drift
R  = baro_sd^2;
fsm = 'PAD';  fsm_t0 = 0;  apo_kf_t = NaN; apo_raw_t = NaN;
raw_max = -inf; raw_cnt = 0; neg_cnt = 0; launch_cnt = 0; land_cnt = 0;
nS = floor(N/10);
L = struct('t',zeros(nS,1),'baro',zeros(nS,1),'acc',zeros(nS,1), ...
           'h_kf',zeros(nS,1),'v_kf',zeros(nS,1),'b_kf',zeros(nS,1),'state',zeros(nS,1));
states = {'PAD','BOOST','COAST','DROGUE','MAIN','LANDED'};
j = 0;
for k = 1:N-1
    tk   = t(k);
    F    = 0;  if tk < mot.tb, F = interp1(mot.t, mot.F, tk); end
    % propellant burns in proportion to impulse delivered (mass flow ~ thrust)
    m    = r.m_dry + r.m_prop * (1 - impulse_so_far(tk, mot)/mot.I);
    rho  = 1.225 * (1 - 2.25577e-5*h(k))^4.2559;      % ISA density
    CdA  = r.Cd*r.A;
    if chute == 1, CdA = CdA + drogue.CdA; end
    if chute == 2, CdA = CdA + main.CdA;   end
    D    = 0.5*rho*CdA*v(k)*abs(v(k));
    a(k) = (F - D)/m - g0;
    if h(k) <= 0 && v(k) <= 0 && a(k) <= 0          % resting on the pad / ground
        a(k) = 0; v(k) = 0;
        if tk > mot.tb && landed_k == N, landed_k = k; end
    end
    v(k+1) = v(k) + a(k)*dt;
    h(k+1) = max(h(k) + v(k)*dt, 0);
    if h(k+1) == 0, v(k+1) = max(v(k+1), 0); end

    % ---------------- flight computer, every 10 ms ----------------
    if mod(k-1, 10) == 0
        j = j + 1;
        baro = h(k) + baro_sd*randn;                      % altitude from pressure
        acc  = min(max(a(k) + g0 + acc_bias + acc_sd*randn, -acc_range), acc_range);  % specific force
        % Kalman filter: state [h; v], input = measured acceleration
        % runs from power-on, so the bias estimate settles while on the pad
        u  = acc - g0;                                    % measured accel minus gravity
        Fk = [1 Ts -0.5*Ts^2; 0 1 -Ts; 0 0 1];  Bk = [0.5*Ts^2; Ts; 0];
        kf.x = Fk*kf.x + Bk*u;
        kf.P = Fk*kf.P*Fk' + Q;
        Hk = [1 0 0];
        K  = kf.P*Hk' / (Hk*kf.P*Hk' + R);
        kf.x = kf.x + K*(baro - Hk*kf.x);
        kf.P = (eye(3) - K*Hk)*kf.P;
        % raw-baro apogee detector (for comparison): 10 readings in a row
        % at least 1 m below the highest reading so far
        if any(strcmp(fsm, {'COAST','DROGUE'})) && isnan(apo_raw_t)
            raw_max = max(raw_max, baro);
            if baro < raw_max - 1, raw_cnt = raw_cnt + 1; else, raw_cnt = 0; end
            if raw_cnt >= 10, apo_raw_t = tk; end
        end
        % flight state machine
        switch fsm
            case 'PAD'
                if acc > 3*g0, launch_cnt = launch_cnt + 1; else, launch_cnt = 0; end
                if launch_cnt >= 5, fsm = 'BOOST'; fsm_t0 = tk; end
            case 'BOOST'
                if acc < 0.5*g0 && tk - fsm_t0 > 0.3, fsm = 'COAST'; end   % burnout: drag only
            case 'COAST'
                if kf.x(2) < 0, neg_cnt = neg_cnt + 1; else, neg_cnt = 0; end
                if neg_cnt >= 5                                   % 50 ms of falling
                    fsm = 'DROGUE'; apo_kf_t = tk; chute = 1; deploy_drogue_t = tk;
                end
            case 'DROGUE'
                if kf.x(1) < main.h, fsm = 'MAIN'; chute = 2; deploy_main_t = tk; end
            case 'MAIN'
                if abs(kf.x(2)) < 1 && kf.x(1) < 5, land_cnt = land_cnt + 1; else, land_cnt = 0; end
                if land_cnt >= 200, fsm = 'LANDED'; end
        end
        L.t(j) = tk; L.baro(j) = baro; L.acc(j) = acc;
        L.h_kf(j) = kf.x(1); L.v_kf(j) = kf.x(2); L.b_kf(j) = kf.x(3);
        L.state(j) = find(strcmp(states, fsm));
    end
    if strcmp(fsm,'LANDED') && k > landed_k + 2000, break; end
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
function J = impulse_so_far(t, mot)
% Total impulse the motor has delivered by time t.
    if t <= 0, J = 0; return; end
    if t >= mot.tb, J = mot.I; return; end
    tt = [mot.t(mot.t < t), t];
    J  = trapz(tt, interp1(mot.t, mot.F, tt));
end

function set_light(f)
% Force a light figure theme (MATLAB R2025a+ may default to dark mode).
    try, theme(f, 'light'); catch, end
end
