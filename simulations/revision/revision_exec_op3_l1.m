function res = revision_exec_op3_l1(S)
% revision_exec_op3_l1 — Op 3 closed loop under the EXACT l1 propellant cost.
%
% Mirrors run_docking's loop exactly (same convergence test, same plant update,
% same a-posteriori Delta-v accounting); only the stage cost changes, from the
% smooth surrogate ||u||^2 to the exact ||u||_1.  The comparison target is the
% published "EMPC + hard terminal eq." run, which has Q = 0 and P = 0, so the
% surrogate and exact problems differ in nothing but the cost.
o = S.op3;

con.u_max               = o.u_max;
con.y_min_active        = true;
con.los_cone.active     = true;
con.los_cone.half_angle = o.los_half_angle;
con.los_cone.n_faces    = 10;            % run_docking's default
con.terminal_eq         = true;
con.use_passive_safety  = false;

n_steps = round(o.t_final / o.dt);
X     = zeros(6, n_steps + 1);
U     = zeros(3, n_steps + 1);
flags = zeros(1, n_steps + 1);
X(:, 1)   = o.x0;
e_k       = o.x0 - o.x_dock;
conv_step = NaN;
n_run     = 0;

for k = 1:n_steps
    if norm(e_k(1:3)) < o.conv_tol
        conv_step = k;
        n_run     = k;
        break
    end
    [u_opt, ~, ~, ef] = revision_mpc_l1(e_k, o.Ad, o.Bd, o.N, con);
    flags(k)   = ef;
    U(:, k)    = u_opt;
    X(:, k+1)  = o.Ad * X(:, k) + o.Bd * u_opt;
    e_k        = X(:, k+1) - o.x_dock;
    n_run      = k + 1;
end

X = X(:, 1:n_run);  U = U(:, 1:n_run);  flags = flags(1:n_run);
dv = sum(vecnorm(U(:, 1:max(n_run-1, 1)), 2, 1)) * o.dt;

res = revision_normalise(X, U, (0:n_run-1)*o.dt, o.dt, conv_step, o.x_dock, ...
                         dv, flags, 'min', 'steps');
res.term_err_6state_m = norm(X(:, end) - o.x_dock);
end
