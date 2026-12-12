function res = revision_exec_op2_track(S, Qt, Rt)
% revision_exec_op2_track — Op-2 standard tracking-MPC baseline.
%
% Transcribed from sim_scenario2_flyaround.m "RUN T": phase-synced N_track-step
% preview of Pi*, terminal cost = DARE(Qt, Rt), zero input feedforward (the NMC
% is a zero-input periodic orbit).  The simulation window is the published
% 6-orbit one, so Delta-v stays comparable with the paper's 12.217 m/s.
o = S.op2;

[~, Pt] = lqr_controller(o.Ad, o.Bd, Qt, Rt);

con.u_max = o.u_max;
con.u_ss  = zeros(3, 1);

X = zeros(6, o.n_sim + 1);
U = zeros(3, o.n_sim);
X(:, 1) = o.x0;

lastwarn('');
for k = 1:o.n_sim
    cols = mod(k - 1 + (1:o.N_track), o.P_per) + 1;   % phase-synced preview
    U(:, k)     = mpc_tracking(X(:, k), o.x_star(:, cols), o.Ad, o.Bd, ...
                               Qt, Rt, Pt, o.N_track, con);
    X(:, k + 1) = o.Ad * X(:, k) + o.Bd * U(:, k);
end
[wmsg, ~] = lastwarn;

res = revision_op2_record(S, X, U, sum(vecnorm(U, 2, 1)) * o.dt, o.n_sim);
res.nmc_b_est_m     = NaN;      % published table reports "--" for the baseline
res.nmc_range_ratio = NaN;
res.qp_all_optimal  = isempty(wmsg) || ~contains(lower(wmsg), 'optimal');
res.infeasible_qp_steps = NaN;  % mpc_tracking does not return exitflags
end
