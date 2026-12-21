function metrics = evaluate_sim_to_real(sim_log_file, real_log_file, save_fig_path)
% EVALUATE_SIM_TO_REAL  Evaluator kuantitatif resmi Juri & Showcase MathWorks.
%   Membandingkan trajektori Hari 1 (SITL/OFFLINE) vs Hari 2 (HARDWARE Pixhawk)
%   menggunakan Bidirectional 3D Geometric Path RMSE (kebal terhadap perbedaan
%   kecepatan akibat headwind/tailwind, namun sensitif terhadap deviasi lintasan).

    if nargin < 3
        save_fig_path = '';
    end

    S_sim  = load(sim_log_file,  'log_data', 'cfg');
    S_real = load(real_log_file, 'log_data', 'cfg');
    sim    = S_sim.log_data;
    real   = S_real.log_data;
    cfg    = S_sim.cfg;

    % Resampling seragam pada progres ternormalisasi tau in [0, 1]
    tau_sim  = sim.t  / max(sim.t(end),  1e-6);
    tau_real = real.t / max(real.t(end), 1e-6);
    tau_grid = linspace(0, 1, 500);

    p_sim  = interp1(tau_sim,  sim.pos_ned',  tau_grid, 'linear', 'extrap')';
    p_real = interp1(tau_real, real.pos_ned', tau_grid, 'linear', 'extrap')';

    % Hitung deviasi geometris 3D & XY (jarak terdekat titik real ke kurva sim)
    N = size(p_real, 2);
    dist_3d_r2s = zeros(1, N);
    dist_xy_r2s = zeros(1, N);
    dist_3d_s2r = zeros(1, N);
    for k = 1:N
        d_vec = p_sim - p_real(:, k);
        [dist_3d_r2s(k), idx_min] = min(sqrt(sum(d_vec.^2, 1)));
        dist_xy_r2s(k) = hypot(d_vec(1, idx_min), d_vec(2, idx_min));
        d_rev = p_real - p_sim(:, k);
        dist_3d_s2r(k) = min(sqrt(sum(d_rev.^2, 1)));
    end

    % Bidirectional Symmetric Path RMSE (mencegah trik hanya diam di Home)
    metrics.rmse_3d_m      = sqrt(0.5 * (mean(dist_3d_r2s.^2) + mean(dist_3d_s2r.^2)));
    metrics.rmse_xy_m      = sqrt(mean(dist_xy_r2s.^2));
    metrics.rmse_alt_m     = sqrt(mean((p_real(3,:) - p_sim(3,:)).^2));
    metrics.max_dev_3d_m   = max(dist_3d_r2s);
    metrics.duration_ratio = real.t(end) / max(sim.t(end), 1e-6);

    % Altitude overshoot terhadap tinggi jelajah takeoff
    alt_sim  = -p_sim(3, :);
    alt_real = -p_real(3, :);
    alt_ref  = cfg.mission.takeoff_alt_m;
    metrics.overshoot_sim_pct  = max(0, (max(alt_sim)  - alt_ref) / alt_ref * 100);
    metrics.overshoot_real_pct = max(0, (max(alt_real) - alt_ref) / alt_ref * 100);

    % Akurasi Payload Drop
    dz = cfg.mission.dropzone_ned(1:2);
    if all(isfinite(real.drop_pos_ned(1:2)))
        metrics.drop_error_real_m = hypot(real.drop_pos_ned(1) - dz(1), real.drop_pos_ned(2) - dz(2));
    else
        metrics.drop_error_real_m = NaN;
    end

    % Formula resmi Pilar 3 Rubrik Penjurian (E_max = 2.0 m -> skala 0..20)
    E_max = 2.0;
    metrics.sim_to_real_score_20 = 20.0 * max(0.0, 1.0 - metrics.rmse_3d_m / E_max);
    metrics.override_count       = sum(real.override);

    %% Cetak Ringkasan Kuantitatif
    fprintf('\n================ HASIL EVALUASI SIM-TO-REAL ================\n');
    fprintf(' 3D Path RMSE (Symmetric)  : %.3f m\n', metrics.rmse_3d_m);
    fprintf(' Horizontal XY Path RMSE   : %.3f m\n', metrics.rmse_xy_m);
    fprintf(' Altitude Z RMSE           : %.3f m\n', metrics.rmse_alt_m);
    fprintf(' Max 3D Path Deviation     : %.3f m\n', metrics.max_dev_3d_m);
    fprintf(' Rasio Durasi (Real/Sim)   : %.2fx\n',  metrics.duration_ratio);
    fprintf(' Overshoot Alt (Sim/Real)  : %.1f%% / %.1f%%\n', metrics.overshoot_sim_pct, metrics.overshoot_real_pct);
    fprintf(' Dropzone Error (Real)     : %.3f m\n', metrics.drop_error_real_m);
    fprintf(' SKOR SIM-TO-REAL (0-20)   : %.2f / 20.00\n', metrics.sim_to_real_score_20);
    fprintf('============================================================\n');

    %% Plot 4-Panel Siap Presentasi Juri & MathWorks
    fig = figure('Name', 'Sim-to-Real Verification Report', 'Color', 'w', 'Position', [100 100 1100 720]);

    subplot(2,2,1); hold on; grid on; axis equal;
    plot(p_sim(2,:),  p_sim(1,:),  'k--', 'LineWidth', 1.8, 'DisplayName', 'Hari 1: Simulasi');
    plot(p_real(2,:), p_real(1,:), 'b-',  'LineWidth', 2.0, 'DisplayName', 'Hari 2: Hardware Pixhawk');
    plot(dz(2), dz(1), 'ro', 'MarkerSize', 9, 'LineWidth', 2, 'DisplayName', 'Dropzone Target');
    xlabel('East [m]'); ylabel('North [m]'); title('Lintasan Horizontal (XY)'); legend('Location','best');

    subplot(2,2,2); hold on; grid on;
    plot(tau_grid * 100, alt_sim,  'k--', 'LineWidth', 1.8, 'DisplayName', 'Simulasi');
    plot(tau_grid * 100, alt_real, 'r-',  'LineWidth', 2.0, 'DisplayName', 'Hardware Pixhawk');
    yline(alt_ref, 'g:', 'LineWidth', 1.5, 'DisplayName', 'Target Takeoff');
    xlabel('Progres Misi [%]'); ylabel('Altitude [m]'); title('Profil Ketinggian (-Z NED)'); legend('Location','best');

    subplot(2,2,3); hold on; grid on;
    plot(tau_grid * 100, dist_3d_r2s, 'm-', 'LineWidth', 1.8);
    yline(metrics.rmse_3d_m, 'k--', sprintf('Symmetric Path RMSE = %.3f m', metrics.rmse_3d_m));
    xlabel('Progres Misi [%]'); ylabel('Deviasi Jalur 3D [m]'); title('Deviasi Geometris Sim-to-Real');

    subplot(2,2,4); axis off;
    summary_txt = { ...
        sprintf('SKOR SIM-TO-REAL: %.2f / 20.00', metrics.sim_to_real_score_20), ...
        '', ...
        sprintf('3D Path RMSE    : %.3f m', metrics.rmse_3d_m), ...
        sprintf('XY Path RMSE    : %.3f m', metrics.rmse_xy_m), ...
        sprintf('Altitude RMSE   : %.3f m', metrics.rmse_alt_m), ...
        sprintf('Dropzone Error  : %.3f m', metrics.drop_error_real_m), ...
        sprintf('Rasio Durasi    : %.2fx',  metrics.duration_ratio), ...
        sprintf('Override Samples: %d',     metrics.override_count)};
    text(0.08, 0.55, summary_txt, 'FontName', 'FixedWidth', 'FontSize', 11, 'FontWeight', 'bold');
    title('Ringkasan Metrik Juri');

    if ~isempty(save_fig_path)
        exportgraphics(fig, save_fig_path, 'Resolution', 200);
    end
end
