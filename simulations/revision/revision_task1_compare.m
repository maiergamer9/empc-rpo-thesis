function cmp = revision_task1_compare(sweep, task0, scope)
% scope: 'brief'    — only the s-values the revision brief asked for
%        'extended' — the full sweep, continued until the baseline fails
if nargin < 3, scope = 'extended'; end
if strcmp(scope, 'brief'), sweep = sweep([sweep.in_brief_grid]); end
% revision_task1_compare — the three comparisons Task 1 asks for.
%
%   1. Pareto front over (duration, Delta-v) among converged baseline runs.
%   2. Duration-matched baseline: lowest-Delta-v ADMISSIBLE baseline that
%      converges no later than the economic variant it is compared against.
%      This is the fair number — the paper already concedes that economic
%      control trades manoeuvre time for propellant.
%   3. Unconstrained-time baseline: lowest Delta-v over all converged runs,
%      a lower bound on what baseline tuning can achieve at any duration.

ops  = [1 2 3];
cmp  = struct('pareto', struct([]), 'matched', struct([]), 'unconstrained', struct([]));
par  = struct([]);  mat = struct([]);  unc = struct([]);

fprintf('\n%s\n', repmat('=', 1, 96));
fprintf('TASK 1 RESULTS  [scope: %s s-grid]\n', scope);
fprintf('%s\n', repmat('=', 1, 96));

for op = ops
    b   = sweep([sweep.op] == op);
    cv  = b([b.converged] & [b.qp_all_optimal]);
    ad  = b([b.admissible]);
    eco = task0([task0.op] == op & strcmp({task0.family}, 'economic'));
    pubb = b([b.is_published_weight]);

    unit = b(1).duration_unit;

    % ---- 1. Pareto front (non-dominated in duration and Delta-v) ----------
    fprintf('\n--- Op %d: Pareto front (converged baselines, non-dominated) ---\n', op);
    if isempty(cv)
        fprintf('  no converged baseline in the sweep\n');
    else
        d = [cv.duration_s];  v = [cv.dv_ms];
        keep = false(1, numel(cv));
        for i = 1:numel(cv)
            dominated = any((d <= d(i) + 1e-9) & (v <= v(i) - 1e-12)) || ...
                        any((d <= d(i) - 1e-9) & (v <= v(i) + 1e-12));
            keep(i) = ~dominated;
        end
        fprintf('  %10s %10s %12s %10s\n', 's', 'dv [m/s]', ['dur [' unit ']'], 'on front');
        for i = 1:numel(cv)
            fprintf('  %10.0e %10.4f %12.4f %10s\n', cv(i).R_scale_s, cv(i).dv_ms, ...
                cv(i).duration_value, mat2str(keep(i)));
            p = struct('op', op, 'R_scale_s', cv(i).R_scale_s, 'dv_ms', cv(i).dv_ms, ...
                'duration_value', cv(i).duration_value, 'duration_unit', unit, ...
                'duration_s', cv(i).duration_s, 'on_pareto_front', keep(i));
            if isempty(par), par = p; else, par(end+1) = p; end %#ok<AGROW>
        end
    end

    % ---- 2. Duration-matched baseline, per economic variant ---------------
    fprintf('\n--- Op %d: duration-matched saving (baseline no slower than the EMPC) ---\n', op);
    fprintf('  %-32s %9s %9s %11s %9s %9s\n', 'economic variant', 'dv_eco', ...
        ['dur [' unit ']'], 'matched s', 'dv_base', 'saving');
    for e = eco
        sel = ad([ad.duration_s] <= e.duration_s * (1 + 1e-9));
        m = struct('op', op, 'economic_variant', e.controller, ...
            'economic_dv_ms', e.dv_ms, 'economic_duration_value', e.duration_value, ...
            'duration_unit', unit, ...
            'published_baseline_dv_ms', pubb.dv_ms, ...
            'saving_vs_published_pct', 100*(pubb.dv_ms - e.dv_ms)/pubb.dv_ms);
        if isempty(sel)
            m.matched_R_scale_s = NaN;  m.matched_baseline_dv_ms = NaN;
            m.matched_baseline_duration_value = NaN;
            m.saving_vs_matched_pct = NaN;
            m.note = 'no admissible baseline converges this fast';
            fprintf('  %-32s %9.4f %9.4f %11s %9s %9s\n', e.controller, e.dv_ms, ...
                e.duration_value, '--', '--', 'n/a');
        else
            [dvb, k] = min([sel.dv_ms]);
            m.matched_R_scale_s = sel(k).R_scale_s;
            m.matched_baseline_dv_ms = dvb;
            m.matched_baseline_duration_value = sel(k).duration_value;
            m.saving_vs_matched_pct = 100*(dvb - e.dv_ms)/dvb;
            m.note = '';
            fprintf('  %-32s %9.4f %9.4f %11.0e %9.4f %8.1f%%\n', e.controller, ...
                e.dv_ms, e.duration_value, sel(k).R_scale_s, dvb, m.saving_vs_matched_pct);
        end
        if isempty(mat), mat = m; else, mat(end+1) = m; end %#ok<AGROW>
    end
    fprintf('  (published-weight baseline: s = %.0e, dv = %.4f m/s)\n', ...
        pubb.R_scale_s, pubb.dv_ms);

    % ---- 3. Unconstrained-time lower bound --------------------------------
    fprintf('\n--- Op %d: unconstrained-time baseline (lower bound on tuning) ---\n', op);
    u = struct('op', op);
    if isempty(cv)
        u.R_scale_s = NaN; u.dv_ms = NaN; u.duration_value = NaN;
        u.duration_unit = unit; u.within_brief_cap = false;
        fprintf('  no converged baseline\n');
    else
        [dvm, k] = min([cv.dv_ms]);
        u.R_scale_s = cv(k).R_scale_s;  u.dv_ms = dvm;
        u.duration_value = cv(k).duration_value;  u.duration_unit = unit;
        u.within_brief_cap = cv(k).within_brief_cap;
        fprintf('  s = %.0e   dv = %.4f m/s   duration = %.4f %s   within brief cap: %s\n', ...
            u.R_scale_s, u.dv_ms, u.duration_value, unit, mat2str(u.within_brief_cap));
        for e = eco
            fprintf('    vs %-30s dv_eco = %8.4f  =>  saving %7.1f%%\n', ...
                e.controller, e.dv_ms, 100*(dvm - e.dv_ms)/dvm);
        end
    end
    if isempty(unc), unc = u; else, unc(end+1) = u; end %#ok<AGROW>
end

fprintf('\n%s\n\n', repmat('=', 1, 96));
cmp.scope         = scope;
cmp.pareto        = par;
cmp.matched       = mat;
cmp.unconstrained = unc;
end
