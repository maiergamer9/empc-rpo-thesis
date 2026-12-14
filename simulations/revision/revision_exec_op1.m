function res = revision_exec_op1(S, cost, con_in, opts)
% revision_exec_op1 — one closed-loop Op-1 (far-range closing) run.
% Everything except the cost struct and the listed constraint toggles is held
% at the published Op-1 configuration.
if nargin < 4, opts = struct(); end
o = S.op1;

con.u_max              = o.u_max;
con.y_min_active       = false;
con.los_cone.active    = false;
con.use_avg_power      = false;
con.avg_power.P_avail  = o.P_avail;
con.use_terminal_ball  = false;
con.use_passive_safety = false;
for f = fieldnames(con_in)'          % caller overrides
    con.(f{1}) = con_in.(f{1});
end

params.x0       = o.x0;
params.x_switch = o.x_switch;
params.dt       = o.dt;
params.N        = o.N;
params.u_max    = o.u_max;
params.t_final  = getfielddef(opts, 't_final', o.t_final);
params.r_KOS    = o.r_KOS;
params.verbose  = false;

r = run_closing(cost, con, params);

res = revision_normalise(r.X, r.U, r.t_vec, o.dt, r.conv_step, o.target, ...
                         r.dv, r.flags, 'h', 'tvec');
res.term_err_6state_m = r.term_dist;    % published Op-1 terminal column
end

function v = getfielddef(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
