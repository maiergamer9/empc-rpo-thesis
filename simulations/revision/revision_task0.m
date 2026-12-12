function [records, runs] = revision_task0(S)
% revision_task0 — Task 0 gate: re-run the ten published configurations and
% compare against the paper table.
%
% Returns one record per configuration plus the full state/input trajectories
% (used, unmodified, by the Task-2 inter-sample check).

%% Published table (the numbers currently in the paper)
%  Columns: op, label, dv, duration (in that op's unit), terminal, steps,
%           and the number of decimals each value is quoted to in the paper.
%  A run counts as reproduced when the computed value ROUNDS to the published
%  one at its quoted precision (and the step count matches exactly) — this is
%  stricter and better defined than a blanket relative tolerance.
pub = { ...
  1, 'Standard MPC',                 31.72,  0.67, 22.17, 21 , 2, 2, 2; ...
  1, 'EMPC + terminal ball',          3.29,  2.00, 43.36, 61 , 2, 2, 2; ...
  1, 'EMPC + CLF terminal cost',      5.98,  1.20, 44.29, 37 , 2, 2, 2; ...
  1, 'EMPC + rho_c regularisation',  18.33,  1.17, 37.32, 36 , 2, 2, 2; ...
  2, 'Standard tracking MPC',        12.217, 0.08, NaN,   NaN, 3, 2, 1; ...
  2, 'EMPC + periodic terminal eq.',  0.071, 2.14, 74.9,  NaN, 3, 2, 1; ...
  2, 'EMPC + phase-sync l_aug',       7.519, 0.08, 75.0,  NaN, 3, 2, 1; ...
  3, 'Standard MPC',                  2.451, 4.00, 0.948, 24 , 3, 2, 3; ...
  3, 'EMPC + CLF terminal cost',      1.314, 7.17, 0.988, 43 , 3, 2, 3; ...
  3, 'EMPC + hard terminal eq.',      1.322, 7.33, 0.691, 44 , 3, 2, 3 };

%% ---- Op 1 configurations (sim_scenario4_closing.m) ----
o1 = S.op1;
cost_std1 = struct('Q', S.Q_dare,          'R', S.R_dare, 'P', o1.P_clf);
cost_A    = struct('Q', zeros(6),          'R', S.R_eco,  'P', zeros(6));
cost_B    = struct('Q', o1.rho_c * eye(6), 'R', S.R_eco,  'P', zeros(6));
cost_C    = struct('Q', zeros(6),          'R', S.R_eco,  'P', o1.P_clf);

con_MPC = struct('use_avg_power', true,  'use_terminal_ball', false);
con_A1  = struct('use_avg_power', false, 'use_terminal_ball', true, ...
                 'terminal_ball', struct('r_switch', 200));
con_B   = struct('use_avg_power', false, 'use_terminal_ball', false);
con_C   = struct('use_avg_power', true,  'use_terminal_ball', false);

%% ---- Op 2 configurations (sim_scenario2_flyaround.m) ----
o2 = S.op2;
cfg_r2 = struct('use_nmc_manifold', true,  'use_periodic_terminal', true, ...
                'x_star', o2.x_star, 'n_sim_override', [], 'use_band', false);
cfg_r5 = struct('use_nmc_manifold', false, 'use_periodic_terminal', false, ...
                'x_star', o2.x_star, 'n_sim_override', [], 'use_band', false);

%% ---- Op 3 configurations (sim_scenario1_docking.m) ----
o3 = S.op3;
cost_std3 = struct('Q', S.Q_dare, 'R', S.R_dare, 'P', o3.P_clf);
cost_eco3 = struct('Q', zeros(6), 'R', S.R_eco,  'P', o3.P_clf);
cost_eq3  = struct('Q', zeros(6), 'R', S.R_eco,  'P', zeros(6));

con_std3 = struct('use_passive_safety', false);
con_eq3  = struct('use_passive_safety', false, 'terminal_eq', true);

%% Execute, in published-table order
exec = { ...
  @() revision_exec_op1(S, cost_std1, con_MPC), 'baseline', 'quadratic Q,R'; ...
  @() revision_exec_op1(S, cost_A,    con_A1),  'economic', 'terminal ball r=200 m'; ...
  @() revision_exec_op1(S, cost_C,    con_C),   'economic', 'CLF terminal cost'; ...
  @() revision_exec_op1(S, cost_B,    con_B),   'economic', 'rho_c stage regularisation'; ...
  @() revision_exec_op2_track(S, eye(6), eye(3)), 'baseline', 'tracking Q=I6,R=I3,N=20'; ...
  @() revision_exec_op2_eco(S, o2.matrices,    cfg_r2), 'economic', 'periodic terminal equality'; ...
  @() revision_exec_op2_eco(S, o2.matrices_r5, cfg_r5), 'economic', 'phase-synced augmented stage cost'; ...
  @() revision_exec_op3(S, cost_std3, con_std3), 'baseline', 'quadratic Q,R'; ...
  @() revision_exec_op3(S, cost_eco3, con_std3), 'economic', 'CLF terminal cost'; ...
  @() revision_exec_op3(S, cost_eq3,  con_eq3),  'economic', 'hard terminal equality' };

fprintf('\n%s\n', repmat('=', 1, 100));
fprintf('TASK 0 — reproduction of the published table\n');
fprintf('%s\n', repmat('=', 1, 100));
fprintf('%-4s %-30s %9s %9s %8s %9s %9s %8s  %s\n', ...
    'Op', 'Controller', 'dv pub', 'dv got', 'd%', 'dur pub', 'dur got', 'steps', 'verdict');

records = struct([]);
runs    = struct([]);
for i = 1:size(exec, 1)
    r = exec{i, 1}();

    op    = pub{i, 1};
    label = pub{i, 2};

    % Terminal column: the paper uses the 6-state norm for Op 1, the
    % position-only norm for Op 3, and b_est for Op 2.  Record all of them.
    switch op
        case 1, term_got = r.term_err_6state_m;       term_kind = '6state';
        case 2, term_got = r.nmc_b_est_m;             term_kind = 'nmc_b';
        case 3, term_got = r.term_err_pos_m;          term_kind = 'position';
    end

    [verdict, d_dv] = classify(pub{i, 3}, r.dv_ms, pub{i, 4}, r.duration_value, ...
                               pub{i, 5}, term_got, pub{i, 6}, r.conv_step, ...
                               pub{i, 7}, pub{i, 8}, pub{i, 9});

    fprintf('%-4d %-30s %9.4g %9.4g %7.2f%% %9.3g %9.3g %4d/%-3s  %s\n', ...
        op, label, pub{i, 3}, r.dv_ms, 100*d_dv, pub{i, 4}, r.duration_value, ...
        iff(isnan(r.conv_step), -1, r.conv_step), num2str(pub{i, 6}), verdict);

    rec = struct();
    rec.task        = 'task0_reproduce';
    rec.op          = op;
    rec.controller  = label;
    rec.family      = exec{i, 2};
    rec.mechanism   = exec{i, 3};
    rec.R_scale_s   = iff(strcmp(exec{i, 2}, 'baseline'), ...
                          iff(op == 2, 1, 1e4), NaN);   % published baseline weight
    rec.dv_ms                      = r.dv_ms;
    rec.dv_published_ms            = pub{i, 3};
    rec.dv_rel_dev                 = d_dv;
    rec.converged                  = r.converged;
    rec.conv_step                  = r.conv_step;
    rec.conv_step_published        = pub{i, 6};
    rec.duration_value             = r.duration_value;
    rec.duration_published         = pub{i, 4};
    rec.duration_unit              = r.duration_unit;
    rec.duration_s                 = r.duration_s;
    rec.duration_convention        = r.duration_convention;
    rec.terminal_value             = term_got;
    rec.terminal_published         = pub{i, 5};
    rec.terminal_kind              = term_kind;
    rec.terminal_err_6state_m      = r.term_err_6state_m;
    rec.terminal_err_pos_m         = r.term_err_pos_m;
    rec.n_steps_simulated          = r.n_steps_simulated;
    rec.qp_all_optimal             = r.qp_all_optimal;
    rec.verdict                    = verdict;
    if isfield(r, 'phase_err_max_last_orbit_m')
        rec.phase_err_max_last_orbit_m = r.phase_err_max_last_orbit_m;
        rec.nmc_b_est_m                = r.nmc_b_est_m;
    else
        rec.phase_err_max_last_orbit_m = NaN;
        rec.nmc_b_est_m                = NaN;
    end

    if isempty(records), records = rec; else, records(end+1) = rec; end %#ok<AGROW>

    % Trajectories for Task 2 (kept out of the JSON — too large)
    rn = struct('op', op, 'controller', label, 'family', exec{i, 2}, ...
                'X', r.X, 'U', r.U, 't', r.t, 'dt', r.dt);
    if isempty(runs), runs = rn; else, runs(end+1) = rn; end %#ok<AGROW>
end

n_ok  = sum(strcmp({records.verdict}, 'reproduced'));
fprintf('%s\n', repmat('-', 1, 100));
fprintf('TASK 0 GATE: %d/%d reproduced', n_ok, numel(records));
if n_ok == numel(records)
    fprintf('  => PASS\n');
else
    fprintf('  => REVIEW REQUIRED (%s)\n', strjoin(unique({records(~strcmp({records.verdict}, ...
        'reproduced')).verdict}), ', '));
end
fprintf('%s\n\n', repmat('=', 1, 100));
end

% ---------------------------------------------------------------------------
function [verdict, d_dv] = classify(dv_p, dv_g, du_p, du_g, tm_p, tm_g, st_p, st_g, ...
                                    dec_dv, dec_du, dec_tm)
% A value is reproduced when it rounds to the published figure at the precision
% the paper quotes it to.  Step counts must match exactly.
d_dv = reldev(dv_p, dv_g);

if isnan(dv_g) || (~isnan(st_p) && isnan(st_g))
    verdict = 'not runnable'; return
end
if ~isnan(st_p) && st_g ~= st_p
    verdict = sprintf('deviating (steps %d vs %d)', st_g, st_p); return
end
bad = {};
if ~rounds_to(dv_g, dv_p, dec_dv), bad{end+1} = 'dv';       end
if ~rounds_to(du_g, du_p, dec_du), bad{end+1} = 'duration'; end
if ~rounds_to(tm_g, tm_p, dec_tm), bad{end+1} = 'terminal'; end
if isempty(bad)
    verdict = 'reproduced';
else
    verdict = ['deviating (' strjoin(bad, ',') ')'];
end
end

function tf = rounds_to(got, pub, dec)
% True when `got` rounds to `pub` at `dec` decimals.  NaN on both sides (a
% column the paper leaves blank) counts as agreement.
if isnan(pub) && isnan(got), tf = true;  return; end
if isnan(pub) || isnan(got), tf = isnan(pub); return; end
tf = abs(round(got, dec) - round(pub, dec)) < 10^(-dec) / 2;
end

function d = reldev(p, g)
if isnan(p) || isnan(g), d = NaN; return; end
if p == 0, d = abs(g); else, d = abs(g - p) / abs(p); end
end

function v = iff(c, a, b)
if c, v = a; else, v = b; end
end
