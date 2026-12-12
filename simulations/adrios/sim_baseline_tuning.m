% sim_baseline_tuning.m
% Baseline fairness study: is the EMPC Δv saving an artefact of an untuned
% standard-MPC baseline?
%
% The headline savings (S1 46%, S4 81-90%, S2 99%) all compare EMPC against a
% single standard-MPC run whose control weight R was fixed once. The obvious
% reviewer objection is that R was never tuned for fuel, so the "saving" is
% just the gap to a badly weighted baseline.
%
% This script removes that objection by sweeping the baseline's control weight
% over many decades and reporting, per operation, the CHEAPEST standard MPC
% that still meets the mission requirement:
%
%   S1 docking    R = γ·R_dare,  γ ∈ [1e-4, 1e10]  req: reach 1 m within 1.5 T
%   S4 closing    R = γ·R_dare,  γ ∈ [1e-4, 1e10]  req: reach 50 m handover ball
%   S2 fly-around R = γ·I,       γ ∈ [1e0,  1e16]  req: capture Π* to 5 m and hold
%
% Two comparisons are reported per operation:
%   (a) vs the CHEAPEST requirement-meeting baseline  — ignores how long it took
%   (b) vs the cheapest baseline that is ALSO NO SLOWER than the EMPC run
%       ("matched performance") — the honest, reviewer-proof number, because a
%       soft R buys fuel economy by converging more slowly.
%
% The EMPC runs are NOT re-tuned: they keep the certified weights/terminal
% costs from the scenario scripts (P_clf comes from the γ=1 DARE weights, so
% Assumption 6 of Amrit et al. (2011) still holds).
%
% Outputs: console Pareto tables, a 3-panel Δv-vs-performance figure, a LaTeX
% second-baseline-row snippet, and a JSON export.

clear; clc;

%% Path setup
script_dir = fileparts(mfilename('fullpath'));
root_dir   = fullfile(script_dir, '..', '..');
addpath(genpath(fullfile(root_dir, 'tools', 'matlab2tikz-master', 'src')));

%% Constants
constants;

%% Sweep grids
gam_reg   = logspace(-4, 10, 15);   % S1 / S4: multiplies R_dare (γ=1 = thesis)
gam_track = logspace( 0, 16, 17);   % S2:      multiplies I     (γ=1 = thesis)

%% Shared DARE design weights (the thesis baseline, γ = 1)
Q_dare = diag([1e-2, 1e-2, 1e-2, 1e0, 1e0, 1e0]);
R_dare = diag([1e4,  1e4,  1e4]);
R_eco  = eye(3);

Ac_cwh = [0      0     0    1     0    0  ;
          0      0     0    0     1    0  ;
          0      0     0    0     0    1  ;
          3*n^2  0     0    0     2*n  0  ;
          0      0     0   -2*n   0    0  ;
          0      0    -n^2  0     0    0 ];
Bc_cwh = [zeros(3,3); eye(3)];

fprintf('%s\n', repmat('=', 1, 78));
fprintf('BASELINE TUNING STUDY — fuel-weighted standard MPC vs EMPC\n');
fprintf('%s\n\n', repmat('=', 1, 78));

% =====================================================================
%% SCENARIO 1 — final docking approach (150 m -> port)
% =====================================================================
dt1      = 10;
N1       = 24;
x01      = [0; 150; 0; 0; 0; 0];
u_max1   = 1e-2;
[Ad1, Bd1] = discretize(Ac_cwh, Bc_cwh, dt1);

[~, P_clf1] = lqr_controller(Ad1, Bd1, Q_dare, R_dare);   % certified CLF (γ=1)

p1.x0      = x01;
p1.x_dock  = zeros(6, 1);
p1.dt      = dt1;
p1.N       = N1;
p1.u_max   = u_max1;
p1.t_final = 1.5 * T;
p1.r_KOS   = 5;
p1.N_safe  = 554;
p1.conv_tol = 1.0;
p1.verbose = false;

c1.u_max               = u_max1;
c1.y_min_active        = true;
c1.los_cone.active     = true;
c1.los_cone.half_angle = pi/6;
c1.use_passive_safety  = false;

fprintf('--- S1 docking: sweeping standard-MPC control weight ---\n');
fprintf('  %10s  %10s  %12s  %10s  %8s\n', ...
    'gamma', 'dv [m/s]', 'conv [min]', 'term [m]', 'QP ok');
s1 = struct('gamma', {}, 'dv', {}, 'conv_min', {}, 'term', {}, 'ok', {});
for i = 1:numel(gam_reg)
    g = gam_reg(i);
    Rg = g * R_dare;
    [~, Pg] = lqr_controller(Ad1, Bd1, Q_dare, Rg);
    r = run_docking(struct('Q', Q_dare, 'R', Rg, 'P', Pg), c1, p1);
    s1(i).gamma    = g;
    s1(i).dv       = r.dv;
    s1(i).conv_min = r.conv_step * dt1 / 60;      % NaN if never converged
    s1(i).term     = norm(r.X(1:3, end));
    s1(i).ok       = all(r.flags(1:max(1, r.n_ctrl)) == 1);
    fprintf('  %10.0e  %10.4f  %12s  %10.3f  %8s\n', g, r.dv, ...
        num2str(s1(i).conv_min, '%.1f'), s1(i).term, mat2str(s1(i).ok));
end

% EMPC reference (unchanged weights: Q=0, R=I, P=P_clf)
r1_empc = run_docking(struct('Q', zeros(6), 'R', R_eco, 'P', P_clf1), c1, p1);
s1_empc = struct('dv', r1_empc.dv, 'conv_min', r1_empc.conv_step * dt1 / 60);
fprintf('  %10s  %10.4f  %12.1f  %10.3f  %8s\n', 'EMPC', s1_empc.dv, ...
    s1_empc.conv_min, norm(r1_empc.X(1:3, end)), ...
    mat2str(all(r1_empc.flags(1:max(1, r1_empc.n_ctrl)) == 1)));

% =====================================================================
%% SCENARIO 4 — far-range closing (10 km -> 300 m handover)
% =====================================================================
dt4      = 120;
N4       = 20;
x04      = [0; 10000; 0; 0; 0; 0];
u_max4   = 1e-2;
P_avail  = 1e-5;
[Ad4, Bd4] = discretize(Ac_cwh, Bc_cwh, dt4);

[~, P_clf4] = lqr_controller(Ad4, Bd4, Q_dare, R_dare);

p4.x0       = x04;
p4.x_switch = [0; 300; 0; 0; 0; 0];
p4.dt       = dt4;
p4.N        = N4;
p4.u_max    = u_max4;
p4.t_final  = 5 * T;
p4.r_KOS    = 50;
p4.verbose  = false;

c4.u_max              = u_max4;
c4.y_min_active       = false;
c4.los_cone.active    = false;
c4.use_avg_power      = true;
c4.avg_power.P_avail  = P_avail;
c4.use_terminal_ball  = false;
c4.use_passive_safety = false;

fprintf('\n--- S4 closing: sweeping standard-MPC control weight ---\n');
fprintf('  %10s  %10s  %12s  %10s  %8s\n', ...
    'gamma', 'dv [m/s]', 'conv [h]', 'term [m]', 'QP ok');
s4 = struct('gamma', {}, 'dv', {}, 'conv_h', {}, 'term', {}, 'ok', {});
for i = 1:numel(gam_reg)
    g = gam_reg(i);
    Rg = g * R_dare;
    [~, Pg] = lqr_controller(Ad4, Bd4, Q_dare, Rg);
    r = run_closing(struct('Q', Q_dare, 'R', Rg, 'P', Pg), c4, p4);
    s4(i).gamma  = g;
    s4(i).dv     = r.dv;
    s4(i).conv_h = r.conv_step * dt4 / 3600;
    s4(i).term   = r.term_dist;
    s4(i).ok     = all(r.flags(1:max(1, r.n_ctrl)) == 1);
    fprintf('  %10.0e  %10.4f  %12s  %10.2f  %8s\n', g, r.dv, ...
        num2str(s4(i).conv_h, '%.2f'), r.term_dist, mat2str(s4(i).ok));
end

% EMPC references: Run A1 (terminal ball) and Run C (CLF terminal cost)
cA1 = c4; cA1.use_terminal_ball = true; cA1.terminal_ball.r_switch = 200;
cA1.use_avg_power = false;
rA1 = run_closing(struct('Q', zeros(6), 'R', R_eco, 'P', zeros(6)), cA1, p4);
rC  = run_closing(struct('Q', zeros(6), 'R', R_eco, 'P', P_clf4),   c4,  p4);
s4_empc = struct('dv_A1', rA1.dv, 'conv_h_A1', rA1.conv_step * dt4 / 3600, ...
                 'dv_C',  rC.dv,  'conv_h_C',  rC.conv_step  * dt4 / 3600);
fprintf('  %10s  %10.4f  %12.2f  %10.2f\n', 'EMPC A1', rA1.dv, s4_empc.conv_h_A1, rA1.term_dist);
fprintf('  %10s  %10.4f  %12.2f  %10.2f\n', 'EMPC C',  rC.dv,  s4_empc.conv_h_C,  rC.term_dist);

% =====================================================================
%% SCENARIO 2 — NMC fly-around (tracking MPC baseline)
% =====================================================================
Pper  = 92;
dt2   = T / Pper;
[Ad2, Bd2] = discretize(Ac_cwh, Bc_cwh, dt2);

b_nmc        = 75;
x_star       = zeros(6, Pper);
x_star(:, 1) = [b_nmc; 0; 0; 0; -2*n*b_nmc; 0];
for k = 1:Pper-1
    x_star(:, k+1) = Ad2 * x_star(:, k);
end

u_max2  = 1e-2;
N2      = Pper;
n_sim2  = 6 * Pper;
x02     = [0; 300; 0; 0; 0; 0];
N_track = 20;                 % as in sim_scenario2_flyaround (conditioning)
cap_tol = 5;                  % [m] phase-error threshold = "orbit captured"

con_track.u_max = u_max2;
con_track.u_ss  = zeros(3, 1);

fprintf('\n--- S2 fly-around: sweeping tracking-MPC control weight ---\n');
fprintf('  %10s  %10s  %12s  %12s  %10s\n', ...
    'gamma', 'dv [m/s]', 'capture', 'err_max [m]', 'held');
s2 = struct('gamma', {}, 'dv', {}, 'cap_orb', {}, 'err_max', {}, 'held', {});
for i = 1:numel(gam_track)
    g  = gam_track(i);
    Qt = eye(6);
    Rt = g * eye(3);
    [~, Pt] = lqr_controller(Ad2, Bd2, Qt, Rt);

    xk = zeros(6, n_sim2 + 1);  uk = zeros(3, n_sim2);
    xk(:, 1) = x02;
    for k = 1:n_sim2
        cols = mod(k - 1 + (1:N_track), Pper) + 1;
        uk(:, k)     = mpc_tracking(xk(:, k), x_star(:, cols), Ad2, Bd2, ...
                                    Qt, Rt, Pt, N_track, con_track);
        xk(:, k + 1) = Ad2 * xk(:, k) + Bd2 * uk(:, k);
    end

    perr = zeros(1, n_sim2 + 1);
    for k = 1:n_sim2 + 1
        perr(k) = norm(xk(:, k) - x_star(:, mod(k - 1, Pper) + 1));
    end
    cap_k   = find(perr < cap_tol, 1);
    err_max = max(perr(max(1, n_sim2 - Pper + 1) : end));   % last orbit

    s2(i).gamma   = g;
    s2(i).dv      = sum(vecnorm(uk, 2, 1)) * dt2;
    if isempty(cap_k), s2(i).cap_orb = NaN; else, s2(i).cap_orb = cap_k / Pper; end
    s2(i).err_max = err_max;
    s2(i).held    = err_max < cap_tol;
    fprintf('  %10.0e  %10.4f  %12s  %12.3e  %10s\n', g, s2(i).dv, ...
        num2str(s2(i).cap_orb, '%.2f'), err_max, mat2str(s2(i).held));
end

% EMPC reference: Run 2 (periodic terminal equality), weights unchanged
Sx2 = zeros(6*N2, 6);  Su2 = zeros(6*N2, 3*N2);
Ad_pow = eye(6);
for i = 1:N2
    Ad_pow = Ad_pow * Ad2;
    Sx2((i-1)*6+1 : i*6, :) = Ad_pow;
    for j = 1:i
        Su2((i-1)*6+1 : i*6, (j-1)*3+1 : j*3) = Ad2^(i-j) * Bd2;
    end
end
pos_idx = zeros(1, 3*N2);
for ki = 1:N2
    pos_idx((ki-1)*3+1 : ki*3) = (ki-1)*6+1 : (ki-1)*6+3;
end
mat2.A_d = Ad2;  mat2.B_d = Bd2;  mat2.Sx = Sx2;  mat2.Su = Su2;
mat2.Sx_pos_all = Sx2(pos_idx, :);  mat2.Su_pos_all = Su2(pos_idx, :);
mat2.H = 2 * eye(3*N2);  mat2.f_vec = zeros(3*N2, 1);
mat2.A_u = [eye(3*N2); -eye(3*N2)];  mat2.b_u = u_max2 * ones(6*N2, 1);

pr2.x0 = x02;  pr2.rho_min = 50;  pr2.rho_max = 200;  pr2.u_max = u_max2;
pr2.N = N2;  pr2.P = Pper;  pr2.n = n;  pr2.dt = dt2;  pr2.n_sim = n_sim2;

cfg2.use_nmc_manifold = true;  cfg2.use_periodic_terminal = true;
cfg2.x_star = x_star;  cfg2.n_sim_override = [];  cfg2.use_band = false;
r2_empc = run_flyaround(cfg2, mat2, pr2);

perr2 = zeros(1, r2_empc.n_sim + 1);
for k = 1:r2_empc.n_sim + 1
    perr2(k) = norm(r2_empc.x_log(:, k) - x_star(:, mod(k - 1, Pper) + 1));
end
cap_k2  = find(perr2 < cap_tol, 1);
s2_empc = struct('dv', r2_empc.dv_total, ...
                 'cap_orb', cap_k2 / Pper, ...
                 'err_max', max(perr2(max(1, r2_empc.n_sim - Pper + 1) : end)));
fprintf('  %10s  %10.4f  %12.2f  %12.3e  %10s\n', 'EMPC', s2_empc.dv, ...
    s2_empc.cap_orb, s2_empc.err_max, 'true');

% =====================================================================
%% Fair-comparison summary
% =====================================================================
% Requirement masks: S1/S4 = converged, S2 = captured Π* and held it.
% A baseline whose QPs do not solve to optimality is not a valid controller,
% so .ok is part of the requirement, not just the convergence flag.
ok1 = ~isnan([s1.conv_min]) & [s1.ok];
ok4 = ~isnan([s4.conv_h])   & [s4.ok];
ok2 = [s2.held] & ~isnan([s2.cap_orb]);

assert(any(ok1) && any(ok4) && any(ok2), ...
    'No requirement-meeting baseline in at least one sweep: widen the gamma grid.');

% best(dv, mask) — cheapest requirement-meeting baseline, ignoring duration.
% matched(dv, perf, mask, perf_empc) — cheapest baseline that also finishes no
% later than the EMPC run.  A soft R trades settling time for fuel, so (b) is
% the only comparison a reviewer cannot dismiss.
best    = @(dv, m)                 min(dv(m));
best_i  = @(dv, m)                 pick(dv, m);
matched = @(dv, perf, m, pe)       matched_dv(dv, perf, m, pe);

dv1 = [s1.dv];  pf1 = [s1.conv_min];
dv4 = [s4.dv];  pf4 = [s4.conv_h];
dv2 = [s2.dv];  pf2 = [s2.cap_orb];

dv1_best = best(dv1, ok1);  i1 = best_i(dv1, ok1);
dv4_best = best(dv4, ok4);  i4 = best_i(dv4, ok4);
dv2_best = best(dv2, ok2);  i2 = best_i(dv2, ok2);

dv1_match    = matched(dv1, pf1, ok1, s1_empc.conv_min);
dv4_match_A1 = matched(dv4, pf4, ok4, s4_empc.conv_h_A1);
dv4_match_C  = matched(dv4, pf4, ok4, s4_empc.conv_h_C);
dv2_match    = matched(dv2, pf2, ok2, s2_empc.cap_orb);

% thesis baseline = γ = 1
j1 = find(gam_reg   == 1, 1);
j4 = j1;
j2 = find(gam_track == 1, 1);

sav = @(base, empc) 100 * (base - empc) / base;

fprintf('\n%s\n', repmat('=', 1, 78));
fprintf('FAIR COMPARISON (a) — EMPC vs cheapest requirement-meeting baseline\n');
fprintf('   (duration unconstrained: the soft-R baseline may be much slower)\n');
fprintf('%s\n', repmat('=', 1, 78));
fprintf('  %-16s  %9s  %9s  %8s  %9s  %9s\n', ...
    'Operation', 'base g=1', 'base best', 'g*', 'EMPC', 'saving');
rowa = @(lbl, dvg1, dvb, gb, dve) fprintf( ...
    '  %-16s  %9.4f  %9.4f  %8.0e  %9.4f  %8.1f%%\n', lbl, dvg1, dvb, gb, dve, sav(dvb, dve));
rowa('S1 docking',      dv1(j1), dv1_best, s1(i1).gamma, s1_empc.dv);
rowa('S4 closing (A1)', dv4(j4), dv4_best, s4(i4).gamma, s4_empc.dv_A1);
rowa('S4 closing (C)',  dv4(j4), dv4_best, s4(i4).gamma, s4_empc.dv_C);
rowa('S2 fly-around',   dv2(j2), dv2_best, s2(i2).gamma, s2_empc.dv);

fprintf('\n%s\n', repmat('=', 1, 78));
fprintf('FAIR COMPARISON (b) — matched performance (baseline no slower than EMPC)\n');
fprintf('%s\n', repmat('=', 1, 78));
fprintf('  %-16s  %11s  %11s  %9s  %9s\n', ...
    'Operation', 'EMPC perf', 'base matched', 'EMPC', 'saving');
fprintf('  %-16s  %7.1f min  %11.4f  %9.4f  %8.1f%%\n', 'S1 docking', ...
    s1_empc.conv_min, dv1_match, s1_empc.dv, sav(dv1_match, s1_empc.dv));
fprintf('  %-16s  %9.2f h  %11.4f  %9.4f  %8.1f%%\n', 'S4 closing (A1)', ...
    s4_empc.conv_h_A1, dv4_match_A1, s4_empc.dv_A1, sav(dv4_match_A1, s4_empc.dv_A1));
fprintf('  %-16s  %9.2f h  %11.4f  %9.4f  %8.1f%%\n', 'S4 closing (C)', ...
    s4_empc.conv_h_C, dv4_match_C, s4_empc.dv_C, sav(dv4_match_C, s4_empc.dv_C));
fprintf('  %-16s  %6.2f orb  %11.4f  %9.4f  %8.1f%%\n', 'S2 fly-around', ...
    s2_empc.cap_orb, dv2_match, s2_empc.dv, sav(dv2_match, s2_empc.dv));

% (c) Mirror metric: how long a fuel-tuned baseline needs to reach the EMPC's Δv.
[iso1, r1ok] = iso_dv_perf(dv1, pf1, ok1, s1_empc.dv);
[iso4a, r4a] = iso_dv_perf(dv4, pf4, ok4, s4_empc.dv_A1);
[iso4c, r4c] = iso_dv_perf(dv4, pf4, ok4, s4_empc.dv_C);
[iso2, r2ok] = iso_dv_perf(dv2, pf2, ok2, s2_empc.dv);

fprintf('\n%s\n', repmat('=', 1, 78));
fprintf('FAIR COMPARISON (c) — time the baseline needs to reach the EMPC Delta-v\n');
fprintf('%s\n', repmat('=', 1, 78));
isorow = @(lbl, unit, iso, ok_flag, pe) fprintf( ...
    '  %-16s  EMPC %7.2f %-4s  baseline %-14s  %s\n', lbl, pe, unit, ...
    tern(ok_flag, sprintf('%.2f %s', iso, unit), 'never'), ...
    tern(ok_flag, sprintf('(%.2fx longer)', iso / pe), '(unreachable: structural)'));
isorow('S1 docking',      'min', iso1,  r1ok, s1_empc.conv_min);
isorow('S4 closing (A1)', 'h',   iso4a, r4a,  s4_empc.conv_h_A1);
isorow('S4 closing (C)',  'h',   iso4c, r4c,  s4_empc.conv_h_C);
isorow('S2 fly-around',   'orb', iso2,  r2ok, s2_empc.cap_orb);
fprintf('  ("never" = no requirement-meeting baseline is as cheap as the EMPC at any R)\n');

fprintf('\n  Saving vs the ORIGINAL (g=1) baseline, for reference:\n');
fprintf('    S1 %.1f%%   S4-A1 %.1f%%   S4-C %.1f%%   S2 %.1f%%\n', ...
    sav(dv1(j1), s1_empc.dv), sav(dv4(j4), s4_empc.dv_A1), ...
    sav(dv4(j4), s4_empc.dv_C), sav(dv2(j2), s2_empc.dv));
fprintf('%s\n\n', repmat('=', 1, 78));

%% Figure: Δv-vs-performance Pareto fronts, EMPC marked
c_base = [0.12 0.47 0.71];
c_empc = [0.85 0.33 0.10];

figb = figure('Name', 'Baseline tuning — Δv vs performance');
figb.Position(3:4) = [1120, 340];

axb(1) = subplot(1, 3, 1); hold on; grid on;
plot([s1(ok1).conv_min], [s1(ok1).dv], 'o-', 'Color', c_base, 'LineWidth', 1.4, ...
    'MarkerFaceColor', c_base, 'DisplayName', 'Std.\ MPC ($R=\gamma R_0$)');
plot(s1_empc.conv_min, s1_empc.dv, 'p', 'Color', c_empc, 'MarkerSize', 13, ...
    'MarkerFaceColor', c_empc, 'DisplayName', 'EMPC');
xlabel('time to 1 m [min]'); ylabel('$\Delta v$ [m/s]', 'Interpreter', 'latex');
title('S1 docking'); legend('Location', 'best', 'Interpreter', 'latex');

axb(2) = subplot(1, 3, 2); hold on; grid on;
plot([s4(ok4).conv_h], [s4(ok4).dv], 'o-', 'Color', c_base, 'LineWidth', 1.4, ...
    'MarkerFaceColor', c_base, 'DisplayName', 'Std.\ MPC');
plot(s4_empc.conv_h_A1, s4_empc.dv_A1, 'p', 'Color', c_empc, 'MarkerSize', 13, ...
    'MarkerFaceColor', c_empc, 'DisplayName', 'EMPC (ball)');
plot(s4_empc.conv_h_C, s4_empc.dv_C, 's', 'Color', c_empc, 'MarkerSize', 9, ...
    'MarkerFaceColor', 'w', 'LineWidth', 1.4, 'DisplayName', 'EMPC (term.\ cost)');
xlabel('time to handover [h]'); ylabel('$\Delta v$ [m/s]', 'Interpreter', 'latex');
title('S4 closing'); legend('Location', 'best', 'Interpreter', 'latex');

axb(3) = subplot(1, 3, 3); hold on; grid on;
set(gca, 'YScale', 'log');
plot([s2(ok2).cap_orb], [s2(ok2).dv], 'o-', 'Color', c_base, 'LineWidth', 1.4, ...
    'MarkerFaceColor', c_base, 'DisplayName', 'Track.\ MPC');
plot(s2_empc.cap_orb, s2_empc.dv, 'p', 'Color', c_empc, 'MarkerSize', 13, ...
    'MarkerFaceColor', c_empc, 'DisplayName', 'EMPC (per.\ term.\ eq.)');
xlabel('capture time [orbits]'); ylabel('$\Delta v$ [m/s]', 'Interpreter', 'latex');
title('S2 fly-around'); legend('Location', 'best', 'Interpreter', 'latex');

%% LaTeX snippet: second baseline row per operation
fig_dir = fullfile(root_dir, 'results', 'figures', 'baseline_tuning');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

tex_path = fullfile(fig_dir, 'baseline_tuning_rows.tex');
ftex = fopen(tex_path, 'w');
fprintf(ftex, '%% Auto-generated by sim_baseline_tuning.m\n');
fprintf(ftex, '%% Second baseline row: fuel-weighted standard MPC.\n');
fprintf(ftex, '%% "best" = cheapest R meeting the requirement; "matched" = cheapest R that\n');
fprintf(ftex, '%% also finishes no later than the EMPC run.\n');
fprintf(ftex, ['Operation & Std.\\ MPC ($\\gamma=1$) & Std.\\ MPC (best $\\gamma$) & ', ...
    'Std.\\ MPC (matched) & EMPC & saving vs.\\ matched \\\\\n']);
fprintf(ftex, '\\midrule\n');
texrow = @(lbl, dvg1, dvb, gb, dvm, dve) fprintf(ftex, ...
    '%s & %.4f & %.4f ($\\gamma=10^{%d}$) & %.4f & %.4f & %.1f\\%% \\\\\n', ...
    lbl, dvg1, dvb, round(log10(gb)), dvm, dve, sav(dvm, dve));
texrow('S1 docking',      dv1(j1), dv1_best, s1(i1).gamma, dv1_match,    s1_empc.dv);
texrow('S4 closing (A1)', dv4(j4), dv4_best, s4(i4).gamma, dv4_match_A1, s4_empc.dv_A1);
texrow('S4 closing (C)',  dv4(j4), dv4_best, s4(i4).gamma, dv4_match_C,  s4_empc.dv_C);
texrow('S2 fly-around',   dv2(j2), dv2_best, s2(i2).gamma, dv2_match,    s2_empc.dv);
fclose(ftex);
fprintf('LaTeX rows exported to %s\n', tex_path);

if exist('matlab2tikz', 'file')
    matlab2tikz(fullfile(fig_dir, 'baseline_tuning_pareto.tex'), ...
        'figurehandle', figb, 'height', '\\figureheight', 'width', '\\figurewidth', ...
        'showInfo', false);
end

%% JSON export
json_data = struct();
json_data.metadata = struct('date', datestr(now, 'yyyy-mm-dd HH:MM:SS'), ...
    'description', 'Standard-MPC baseline control-weight sweep vs EMPC', ...
    'gamma_grid_regulation', gam_reg, 'gamma_grid_tracking', gam_track, ...
    'Q_dare', Q_dare, 'R_dare_gamma1', R_dare, 'R_eco', R_eco, ...
    'capture_tol_m', cap_tol);
json_data.s1_docking   = struct('sweep', s1, 'empc', s1_empc, ...
    'dv_best_feasible', dv1_best, 'gamma_best', s1(i1).gamma, ...
    'saving_vs_best_pct', sav(dv1_best, s1_empc.dv), ...
    'dv_matched_performance', dv1_match, ...
    'saving_vs_matched_pct', sav(dv1_match, s1_empc.dv), ...
    'saving_vs_gamma1_pct', sav(dv1(j1), s1_empc.dv));
json_data.s4_closing   = struct('sweep', s4, 'empc', s4_empc, ...
    'dv_best_feasible', dv4_best, 'gamma_best', s4(i4).gamma, ...
    'saving_A1_vs_best_pct', sav(dv4_best, s4_empc.dv_A1), ...
    'saving_C_vs_best_pct',  sav(dv4_best, s4_empc.dv_C), ...
    'dv_matched_A1', dv4_match_A1, 'dv_matched_C', dv4_match_C, ...
    'saving_A1_vs_matched_pct', sav(dv4_match_A1, s4_empc.dv_A1), ...
    'saving_C_vs_matched_pct',  sav(dv4_match_C,  s4_empc.dv_C), ...
    'saving_A1_vs_gamma1_pct', sav(dv4(j4), s4_empc.dv_A1));
json_data.s2_flyaround = struct('sweep', s2, 'empc', s2_empc, ...
    'dv_best_feasible', dv2_best, 'gamma_best', s2(i2).gamma, ...
    'saving_vs_best_pct', sav(dv2_best, s2_empc.dv), ...
    'dv_matched_performance', dv2_match, ...
    'saving_vs_matched_pct', sav(dv2_match, s2_empc.dv), ...
    'saving_vs_gamma1_pct', sav(dv2(j2), s2_empc.dv));

json_data.iso_dv_duration = struct( ...
    's1_docking_min',      iso1,  's1_reachable', r1ok, ...
    's4_closing_A1_h',     iso4a, 's4_A1_reachable', r4a, ...
    's4_closing_C_h',      iso4c, 's4_C_reachable',  r4c, ...
    's2_flyaround_orbits', iso2,  's2_reachable', r2ok);

json_path = fullfile(root_dir, 'exports', 'scenarios', 'sim_baseline_tuning.json');
fid = fopen(json_path, 'w');
fprintf(fid, '%s', jsonencode(json_data, 'PrettyPrint', true));
fclose(fid);
fprintf('JSON exported to %s\n', json_path);


%% Local helpers
function [p_iso, reachable] = iso_dv_perf(dv, perf, mask, dv_target)
% Performance (duration) at which the requirement-meeting baseline frontier
% first reaches dv_target, by interpolation on its lower envelope.
% reachable = false when no feasible R is that fuel-efficient at all.
    d = dv(mask);  pp = perf(mask);
    [pp, o] = sort(pp);  d = d(o);
    env  = cummin(d);                       % lower envelope vs duration
    keep = [true, diff(env) < 0];           % strictly improving points only
    pe = pp(keep);  de = env(keep);
    if dv_target < de(end)
        p_iso = NaN;   reachable = false;
    elseif dv_target >= de(1)
        p_iso = pe(1); reachable = true;    % already cheaper at the fastest point
    else
        p_iso = interp1(de, pe, dv_target);  reachable = true;
    end
end

function out = tern(c, a, b)
    if c, out = a; else, out = b; end
end

function dv_m = matched_dv(dv, perf, mask, perf_empc)
% Cheapest requirement-meeting baseline that finishes no later than the EMPC.
% NaN if the EMPC is strictly faster than every feasible baseline.
    sel = mask & (perf <= perf_empc * (1 + 1e-9));
    if any(sel), dv_m = min(dv(sel)); else, dv_m = NaN; end
end

function idx = pick(dv, mask)
% Index (into the full grid) of the cheapest masked entry.
    cand       = find(mask);
    [~, k]     = min(dv(cand));
    idx        = cand(k);
end
