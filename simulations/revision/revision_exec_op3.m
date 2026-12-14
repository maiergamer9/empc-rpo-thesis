function res = revision_exec_op3(S, cost, con_in, opts)
% revision_exec_op3 — one closed-loop Op-3 (final docking) run.
if nargin < 4, opts = struct(); end
o = S.op3;

con.u_max               = o.u_max;
con.y_min_active        = true;
con.los_cone.active     = true;
con.los_cone.half_angle = o.los_half_angle;
con.use_passive_safety  = false;
for f = fieldnames(con_in)'
    con.(f{1}) = con_in.(f{1});
end

params.x0       = o.x0;
params.x_dock   = o.x_dock;
params.dt       = o.dt;
params.N        = o.N;
params.u_max    = o.u_max;
params.t_final  = getfielddef(opts, 't_final', o.t_final);
params.r_KOS    = o.r_KOS;
params.N_safe   = o.N_safe;
params.conv_tol = o.conv_tol;
params.verbose  = false;

r = run_docking(cost, con, params);

res = revision_normalise(r.X, r.U, r.t_vec, o.dt, r.conv_step, o.target, ...
                         r.dv, r.flags, 'min', 'steps');
res.term_err_6state_m = r.term_dist;
end

function v = getfielddef(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
