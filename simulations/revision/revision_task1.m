function [records, cmp_brief, cmp_ext] = revision_task1(S, task0_records)
% revision_task1 — fuel-weighted baseline sweep.
%
% Sweeps ONLY the baseline control weight R = s*I3 and recomputes the baseline
% terminal cost as the matching DARE cost-to-go P = DARE(Q, s*I3).  (Freezing P
% at the s=1e4 solution while changing R would leave the terminal cost
% inconsistent with the stage cost and would weaken the baseline — the opposite
% of what this task is for.)  Everything else — N, dt, u_max, constraints,
% convergence criterion, plant — is held at the published configuration.
%
% Economic configurations are NOT touched; their numbers come from Task 0.

%% Admissibility caps from the revision brief.
% The published t_final values (Op 1: 7.70 h, Op 3: 2.31 h) already exceed
% these, so runs are simulated with the published cap and then judged against
% the brief's cap.  Both are recorded, so either rule can be applied later.
cap_s = struct('op1', 6*3600, 'op2', 4, 'op3', 60*60);   % op2 in orbits

% The brief asks for s up to 1e8 (Ops 1, 3) and 1e6 (Op 2).  At those upper
% ends Delta-v is still falling monotonically, so the duration-matched saving
% computed on the requested grid alone is a grid-truncation artefact.  The grid
% is therefore extended until the baseline stops meeting its requirement, and
% every record carries `in_brief_grid` so both answers can be reported.
brief_13 = [1e2 1e3 1e4 1e5 1e6 1e7 1e8];        % as requested (Ops 1, 3)
brief_2  = [1e0 1e1 1e2 1e3 1e4 1e5 1e6];        % as requested (Op 2)
grid_13  = 10.^(2:14);
grid_2   = 10.^(0:16);

records = struct([]);

%% ------------------------------------------------------------------ Op 1
o1 = S.op1;
con_MPC = struct('use_avg_power', true, 'use_terminal_ball', false);
fprintf('\n%s\n', repmat('=', 1, 92));
fprintf('TASK 1 — Op 1 (far-range closing) baseline sweep, R = s*I3, Q_dare fixed\n');
fprintf('%s\n', repmat('=', 1, 92));
hdr1();
for s = grid_13
    [~, Ps] = lqr_controller(o1.Ad, o1.Bd, S.Q_dare, s * eye(3));
    r = revision_exec_op1(S, struct('Q', S.Q_dare, 'R', s*eye(3), 'P', Ps), con_MPC);
    rec = mkrec(1, 'Standard MPC (swept R)', s, r, r.term_err_6state_m, '6state', ...
                cap_s.op1, 'h', ismember(s, brief_13));
    row(rec, r);
    records = push(records, rec);
end

%% ------------------------------------------------------------------ Op 2
fprintf('\n%s\n', repmat('=', 1, 92));
fprintf('TASK 1 — Op 2 (NMC acquisition) tracking baseline sweep, R = s*I3, Q=I6 fixed\n');
fprintf('  (simulation window held at the published 6 orbits so Delta-v stays comparable;\n');
fprintf('   capture is required within %g orbits)\n', cap_s.op2);
fprintf('%s\n', repmat('=', 1, 92));
hdr1();
for s = grid_2
    r = revision_exec_op2_track(S, eye(6), s * eye(3));
    rec = mkrec(2, 'Standard tracking MPC (swept R)', s, r, r.phase_err_max_last_orbit_m, ...
                'phase_err_max_last_orbit', cap_s.op2, 'orbits', ismember(s, brief_2));
    row(rec, r);
    records = push(records, rec);
end

%% ------------------------------------------------------------------ Op 3
o3 = S.op3;
con_std3 = struct('use_passive_safety', false);
fprintf('\n%s\n', repmat('=', 1, 92));
fprintf('TASK 1 — Op 3 (final docking) baseline sweep, R = s*I3, Q_dare fixed\n');
fprintf('%s\n', repmat('=', 1, 92));
hdr1();
for s = grid_13
    [~, Ps] = lqr_controller(o3.Ad, o3.Bd, S.Q_dare, s * eye(3));
    r = revision_exec_op3(S, struct('Q', S.Q_dare, 'R', s*eye(3), 'P', Ps), con_std3);
    rec = mkrec(3, 'Standard MPC (swept R)', s, r, r.term_err_pos_m, 'position', ...
                cap_s.op3, 'min', ismember(s, brief_13));
    row(rec, r);
    records = push(records, rec);
end

%% ------------------------------------------------------------- comparisons
cmp_brief = revision_task1_compare(records, task0_records, 'brief');
cmp_ext   = revision_task1_compare(records, task0_records, 'extended');
end

% ===========================================================================
function hdr1()
fprintf('%10s %10s %17s %8s %12s %10s %8s %8s\n', ...
    's', 'dv [m/s]', 'duration', 'steps', 'terminal', 'converged', 'QP ok', 'in brief');
end

function row(rec, r)
fprintf('%10.0e %10.4f %9.4f %-7s %8d %12.4g %10s %8s %8s\n', ...
    rec.R_scale_s, rec.dv_ms, nan2(rec.duration_value), rec.duration_unit, ...
    iff(isnan(rec.conv_step), -1, rec.conv_step), rec.terminal_value, ...
    mat2str(rec.converged), mat2str(r.qp_all_optimal), mat2str(rec.in_brief_grid));
end

function rec = mkrec(op, label, s, r, term_val, term_kind, cap, unit, in_brief)
rec = struct();
rec.task       = 'task1_baseline_sweep';
rec.op         = op;
rec.controller = label;
rec.family     = 'baseline';
rec.mechanism  = sprintf('R = %g*I3, terminal cost = DARE(Q, R)', s);
rec.R_scale_s  = s;
rec.is_published_weight = (op == 2 && s == 1) || (op ~= 2 && s == 1e4);
rec.in_brief_grid       = in_brief;
rec.dv_ms      = r.dv_ms;
rec.converged  = r.converged;
rec.conv_step  = r.conv_step;
rec.duration_value      = r.duration_value;
rec.duration_unit       = unit;
rec.duration_s          = r.duration_s;
rec.duration_convention = r.duration_convention;
rec.terminal_value      = term_val;
rec.terminal_kind       = term_kind;
rec.terminal_err_6state_m = r.term_err_6state_m;
rec.terminal_err_pos_m    = r.term_err_pos_m;
rec.n_steps_simulated     = r.n_steps_simulated;
rec.qp_all_optimal        = r.qp_all_optimal;
% Admissible = met the convergence criterion within the brief's time cap.
if op == 2
    rec.within_brief_cap = r.converged && r.duration_value <= cap;
else
    rec.within_brief_cap = r.converged && r.duration_s <= cap;
end
rec.admissible   = rec.converged && rec.within_brief_cap && rec.qp_all_optimal;
rec.brief_cap    = cap;
end

function a = push(a, r)
if isempty(a), a = r; else, a(end+1) = r; end
end

function v = nan2(x), v = x; if isnan(x), v = -1; end, end
function v = iff(c, a, b), if c, v = a; else, v = b; end, end
