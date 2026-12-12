function [records, run_l1] = revision_task3(S)
% revision_task3 — exact l1 propellant cost on Op 3 (the cheapest operation).
%
% The published economic controllers minimise ||u||^2 as a smooth surrogate for
% the propellant cost.  This re-solves ONE operation with the exact ||u||_1
% stage cost as an LP (positive/negative split, linprog) and compares.
%
% The comparison target is the published "EMPC + hard terminal eq." run, whose
% Q = 0 and P = 0: surrogate and exact problems then differ in the stage cost
% and nothing else.  Nothing else is changed, and no other operation is touched.
%
% YALMIP, which the brief mentions as the SOCP route, is not present in this
% repository (tools/ contains only matlab2tikz), so the LP route is used.
o = S.op3;

% --- exact l1 ------------------------------------------------------------
r_l1 = revision_exec_op3_l1(S);

% --- published surrogate, re-run here for a side-by-side -----------------
r_sg = revision_exec_op3(S, struct('Q', zeros(6), 'R', S.R_eco, 'P', zeros(6)), ...
                         struct('use_passive_safety', false, 'terminal_eq', true));

fprintf('\n%s\n', repmat('=', 1, 92));
fprintf('TASK 3 — exact l1 propellant cost vs the smooth surrogate (Op 3, hard terminal eq.)\n');
fprintf('%s\n', repmat('=', 1, 92));
fprintf('  %-26s %10s %12s %10s %10s %10s\n', 'stage cost', 'dv [m/s]', ...
    'sum|u|_1 [m/s]', 'steps', 'dur [min]', 'term [m]');
rows = {'surrogate  l = ||u||^2', r_sg; 'exact      l = ||u||_1', r_l1};
records = struct([]);
for i = 1:2
    r = rows{i, 2};
    n_ctrl = size(r.U, 2) - 1;
    l1 = sum(sum(abs(r.U(:, 1:max(n_ctrl, 1))), 1)) * o.dt;
    fprintf('  %-26s %10.4f %12.4f %10d %10.2f %10.4f\n', rows{i, 1}, r.dv_ms, l1, ...
        r.conv_step, r.duration_value, r.term_err_pos_m);

    rec = struct();
    rec.task        = 'task3_exact_l1';
    rec.op          = 3;
    rec.controller  = 'EMPC + hard terminal eq.';
    rec.family      = 'economic';
    rec.stage_cost  = rows{i, 1};
    rec.solver      = iff(i == 1, 'quadprog', 'linprog');
    rec.dv_ms              = r.dv_ms;
    rec.l1_accumulated_ms  = l1;
    rec.converged          = r.converged;
    rec.conv_step          = r.conv_step;
    rec.duration_value     = r.duration_value;
    rec.duration_unit      = 'min';
    rec.duration_s         = r.duration_s;
    rec.terminal_err_pos_m    = r.term_err_pos_m;
    rec.terminal_err_6state_m = r.term_err_6state_m;
    rec.all_subproblems_optimal = r.qp_all_optimal;
    records = push(records, rec);
end

d_dv = 100 * (records(1).dv_ms - records(2).dv_ms) / records(1).dv_ms;
d_l1 = 100 * (records(1).l1_accumulated_ms - records(2).l1_accumulated_ms) / ...
       records(1).l1_accumulated_ms;
d_t  = records(2).duration_value / records(1).duration_value;
fprintf('\n  Exact cost vs surrogate: Delta-v %+.2f%%, sum|u|_1 %+.2f%%, duration %.2fx\n', ...
    -d_dv, -d_l1, d_t);
fprintf('  => the surrogate costs %.2f%% more propellant and converges %.2fx faster.\n', ...
    d_dv, d_t);
fprintf('%s\n\n', repmat('=', 1, 92));

for i = 1:2
    records(i).dv_vs_surrogate_pct = iff(i == 1, 0, -d_dv);
    records(i).l1_vs_surrogate_pct = iff(i == 1, 0, -d_l1);
    records(i).duration_ratio_vs_surrogate = iff(i == 1, 1, d_t);
end

run_l1 = struct('op', 3, 'controller', 'EMPC + hard term. eq. (exact l1)', ...
                'family', 'economic', 'X', r_l1.X, 'U', r_l1.U, ...
                't', r_l1.t, 'dt', r_l1.dt);
end

function a = push(a, r)
if isempty(a), a = r; else, a(end+1) = r; end
end
function v = iff(c, a, b), if c, v = a; else, v = b; end, end
