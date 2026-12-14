function [u_opt, U_opt, X_pred, exitflag] = revision_mpc_l1(x0, Ad, Bd, N, con)
% revision_mpc_l1 — exact l1-propellant MPC step, solved as an LP.
%
%   min  sum_i ||u_i||_1   s.t.  the SAME constraints the published economic
%                                controller uses (input bounds, y >= 0, LoS
%                                polygon, hard terminal equality x(N) = 0)
%
% Standard positive/negative split: u = up - um with up, um >= 0, and
% 0 <= up, um <= u_max, which gives -u_max <= u <= u_max exactly.  Minimising
% sum(up + um) makes the pair complementary at the optimum, so the objective is
% exactly sum_i ||u_i||_1.
%
% This lives under simulations/revision/ rather than src/control/ so that the
% published controllers stay byte-identical and Task 0 remains reproducible.
%
% Note: ||u||_1 is the exact propellant cost for independently throttled body
% axes.  The reported Delta-v stays sum(||u_k||_2)*dt, as everywhere else, so
% the surrogate and exact-cost runs are compared on the same metric.

n_x = size(Ad, 1);
n_u = size(Bd, 2);

%% Condensed prediction matrices (identical construction to mpc_regulation)
Sx = zeros(n_x * N, n_x);
Su = zeros(n_x * N, n_u * N);
Ad_pow = eye(n_x);
for i = 1:N
    Ad_pow = Ad_pow * Ad;
    Sx((i-1)*n_x+1 : i*n_x, :) = Ad_pow;
    for j = 1:i
        Su((i-1)*n_x+1 : i*n_x, (j-1)*n_u+1 : j*n_u) = Ad^(i-j) * Bd;
    end
end

%% Terminal equality x(N) = x_target (default: the origin, in error coords)
Aeq_U = Su(end-n_x+1:end, :);
if isfield(con, 'x_target')
    beq = con.x_target - Sx(end-n_x+1:end, :) * x0;
else
    beq = -Sx(end-n_x+1:end, :) * x0;
end

%% Path/input constraints, from the same builder the published controllers use
[A_ineq, b_ineq, lb_U, ub_U] = constraints(x0, Sx, Su, N, n_u, con);

%% Lift to the split variable z = [up; um]
nU = n_u * N;
c  = ones(2*nU, 1);                       % sum(up + um) = sum ||u||_1
if isempty(A_ineq)
    A = [];  b = [];
else
    A = [A_ineq, -A_ineq];  b = b_ineq;
end
Aeq = [Aeq_U, -Aeq_U];
lb  = zeros(2*nU, 1);
ub  = [abs(ub_U); abs(lb_U)];             % 0 <= up <= u_max, 0 <= um <= u_max

opts = optimoptions('linprog', 'Display', 'off');
[z, ~, exitflag] = linprog(c, A, b, Aeq, beq, lb, ub, opts);

if exitflag ~= 1 || isempty(z)
    warning('revision_mpc_l1: LP did not solve to optimality. exitflag = %d', exitflag);
    U_opt  = zeros(nU, 1);
    u_opt  = zeros(n_u, 1);
    X_pred = nan(n_x, N+1);
    return
end

U_opt = z(1:nU) - z(nU+1:end);
u_opt = U_opt(1:n_u);

X_pred = zeros(n_x, N+1);
X_pred(:, 1) = x0;
for i = 1:N
    X_pred(:, i+1) = Ad * X_pred(:, i) + Bd * U_opt((i-1)*n_u+1 : i*n_u);
end
end
