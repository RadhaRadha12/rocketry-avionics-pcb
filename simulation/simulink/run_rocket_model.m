%% Run rocket_model.slx, check results, save plots and a model picture (added Dec 2026)
here = fileparts(mfilename('fullpath'));  cd(here);  addpath(fullfile(here, '..'));
mdl = 'rocket_model';
if ~exist(fullfile(here, [mdl '.slx']), 'file'), build_rocket_model; end
rocket_params;
load_system(mdl);
out = sim(mdl);
outDir = fullfile(here, 'results');  if ~exist(outDir, 'dir'), mkdir(outDir); end
gs = @(n) deal(out.(n).Time, squeeze(out.(n).Data));
[t, h] = gs('h');  [~, v] = gs('v');  [~, a] = gs('a');
[tc, hk] = gs('h_kf');  [~, vk] = gs('v_kf');  [~, bk] = gs('b_kf');  [~, st] = gs('state');
[~, ch] = gs('chute');  [~, ar] = gs('apoRaw');  [~, baro] = gs('baro');  [~, q] = gs('q');

[hA, k] = max(h);  tA = t(k);
tDrog = tc(find(ch >= 1, 1));  tMain = tc(find(ch >= 2, 1));  tRaw = tc(find(ar > 0, 1));
fprintf('\n--- Simulink rocket model results ---\n');
fprintf('Max velocity / boost accel  : %.0f m/s / %.1f g (touchdown spike from the ground clamp excluded)\n', max(v), max(a(t < 5))/g0);
fprintf('True apogee                 : %.0f m at %.2f s\n', hA, tA);
fprintf('Apogee detected (KF)        : %+.2f s after true apogee\n', tDrog - tA);
fprintf('Apogee detected (raw baro)  : %+.2f s after true apogee\n', tRaw - tA);
fprintf('Main deployed at true alt.  : %.0f m\n', interp1(t, h, tMain));
fprintf('Accel offset true/estimated : %.3f / %.3f m/s^2\n', sens.acc_bias, mean(bk(st == 4 | st == 5)));
fprintf('MS4525DO at full scale for  : %.1f s\n', sum(q >= 0.999*sens.q_max)*sens.Ts);

f = figure('Color','w','Position',[100 100 900 700]);  try, theme(f,'light'); catch, end
tiledlayout(f, 3, 1, 'TileSpacing','compact');
nexttile; plot(tc, baro, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 3); hold on;
plot(t, h, 'k', 'LineWidth', 1.3); plot(tc, hk, 'b--', 'LineWidth', 1.1);
xline(tDrog, 'r', 'Drogue'); xline(tMain, 'm', 'Main'); ylabel('Altitude (m)'); grid on;
legend('BMP390', 'True', 'Kalman filter'); title('Simulink model: rocket flight and avionics');
nexttile; plot(t, v, 'k', 'LineWidth', 1.2); hold on; plot(tc, vk, 'b--', 'LineWidth', 1.1);
ylabel('Velocity (m/s)'); legend('True', 'Kalman filter'); grid on;
nexttile; stairs(tc, st, 'LineWidth', 1.4); yticks(1:6); yticklabels({'PAD','BOOST','COAST','DROGUE','MAIN','LANDED'});
ylim([0.5 6.5]); xlabel('Time (s)'); grid on;
exportgraphics(f, fullfile(outDir, 'rocket_simulink_results.png'), 'Resolution', 150);
print(['-s' mdl], '-dpng', '-r150', fullfile(outDir, 'rocket_simulink_model.png'));
