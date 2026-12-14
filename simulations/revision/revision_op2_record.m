function res = revision_op2_record(S, X, U, dv, n_sim)
% revision_op2_record — common Op-2 record.
%
% "Convergence" for Op 2 is CAPTURE of Pi*, using the published criterion from
% sim_scenario2_flyaround.m/capture_step: the first step from which the phase
% error stays at or below cap_tol for the remainder of the run.  Duration is
% reported in orbits as (k-1)/P, matching the published table.
o = S.op2;

perr = zeros(1, n_sim + 1);
for k = 1:n_sim + 1
    perr(k) = norm(X(:, k) - o.x_star(:, mod(k - 1, o.P_per) + 1));
end

below = perr <= o.cap_tol;
cap_k = NaN;
for k = 1:numel(below)
    if all(below(k:end)), cap_k = k; break; end
end

res.X  = X;
res.U  = U;
res.t  = (0:n_sim) * o.dt;
res.dt = o.dt;
res.dv_ms             = dv;
res.conv_step         = cap_k;
res.converged         = ~isnan(cap_k);
res.n_steps_simulated = n_sim;

if res.converged
    res.duration_value = (cap_k - 1) / o.P_per;        % orbits
    res.duration_s     = (cap_k - 1) * o.dt;
else
    res.duration_value = NaN;
    res.duration_s     = NaN;
end
res.duration_s_tvec     = res.duration_s;
res.duration_s_steps    = res.duration_s;
res.duration_unit       = 'orbits';
res.duration_convention = 'capture';

last = max(1, n_sim - o.P_per + 1) : n_sim + 1;        % final orbit
res.phase_err_max_last_orbit_m  = max(perr(last));
res.phase_err_mean_last_orbit_m = mean(perr(last));
res.term_err_6state_m = NaN;     % not meaningful for a periodic-orbit task
res.term_err_pos_m    = NaN;
res.phase_err         = perr;
end
