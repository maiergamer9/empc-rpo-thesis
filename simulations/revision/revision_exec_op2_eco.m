function res = revision_exec_op2_eco(S, matrices, run_cfg)
% revision_exec_op2_eco — one economic Op-2 (NMC acquisition) run via run_flyaround.
o = S.op2;

params    = o.params_base;
params.x0 = o.x0;

r = run_flyaround(run_cfg, matrices, params);

res = revision_op2_record(S, r.x_log, r.u_log, r.dv_total, r.n_sim);
res.nmc_b_est_m        = r.b_est;
res.nmc_range_ratio    = r.ratio_2to1;
res.qp_all_optimal     = (sum(r.exitflag_log ~= 1) == 0);
res.infeasible_qp_steps = sum(r.exitflag_log ~= 1);
end
