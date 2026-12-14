function records = revision_task2(S, runs, n_sub)
% revision_task2 — inter-sample path-constraint check.
%
% Pure post-processing: no re-optimisation.  The applied input is constant on
% each control interval, so the continuous CWH flow there is exactly
%       x(tau) = Ad(tau)*x_k + Bd(tau)*u_k,   0 < tau <= dt,
% with (Ad,Bd) the ZOH pair for sub-step tau.  The sub-grid is therefore the
% EXACT continuous trajectory (no integration error), which is strictly better
% than adaptive integration here.  A built-in assertion confirms that each
% interval's last sub-point lands on the next closed-loop node.
%
% Every constraint is evaluated twice — at the control nodes only, and on the
% fine sub-grid — so the inter-sample margin loss is reported directly.  That
% difference is the quantity the node-wise-enforcement concern is about.
%
% Constraint inventory, and whether the QP actually enforces it:
%   Op 1 (closing)   input bound                     QP-enforced
%                    keep-out sphere r_KOS = 50 m    NOT enforced (mission-level)
%                    terminal ball r = 200 m         prediction-terminal, not a path cstr
%   Op 2 (NMC)       input bound                     QP-enforced
%                    range band [50, 200] m          NOT enforced (use_band = false)
%   Op 3 (docking)   input bound                     QP-enforced
%                    y >= 0 half-space               QP-enforced at nodes
%                    LoS cone, 30 deg half-angle     QP-enforced at nodes as a
%                                                    10-face INSCRIBED polygon
%
% Sign convention: all violation measures are signed, POSITIVE when violated.

if nargin < 3, n_sub = 200; end     % brief asks for >= 100 substeps
ROUNDOFF = 1e-10;                   % below this, a positive value is round-off

records = struct([]);

fprintf('\n%s\n', repmat('=', 1, 118));
fprintf('TASK 2 — inter-sample constraint check (%d substeps/interval, exact ZOH flow)\n', n_sub);
fprintf('%s\n', repmat('=', 1, 118));
fprintf('%-3s %-29s %-31s %-4s %12s %12s %11s %9s\n', ...
    'Op', 'Controller', 'Constraint', 'QP', 'max@nodes', 'max@subgrid', 't_max [s]', 'frac');

for ii = 1:numel(runs)
    r  = runs(ii);
    op = r.op;
    switch op
        case 1, o = S.op1;
        case 2, o = S.op2;
        case 3, o = S.op3;
    end

    n_ctrl = size(r.X, 2) - 1;
    U      = r.U(:, 1:n_ctrl);

    [Xs, Ts, node_err] = subgrid_propagate(S.Ac, S.Bc, r.X, U, r.dt, n_sub);
    assert(node_err < 1e-6, ...
        'sub-grid propagation disagrees with closed-loop nodes by %.3e (op %d, %s)', ...
        node_err, op, r.controller);
    Tn = (0:n_ctrl) * r.dt;          % node times

    cons = {};
    % --- input bound (every operation) ------------------------------------
    % Constant between nodes under ZOH, so node and sub-grid agree by
    % construction; included to confirm that explicitly.
    uinf = max(abs(U), [], 1);
    cons{end+1} = mkcon('input bound |u|_inf <= u_max', true, 'm/s^2', ...
                        uinf - o.u_max, Tn(1:n_ctrl), uinf - o.u_max, Tn(1:n_ctrl));

    switch op
        case 1
            cons{end+1} = poscon('keep-out sphere r >= 50 m', false, ...
                @(P) o.r_KOS - vecnorm(P(1:3, :), 2, 1), r.X, Tn, Xs, Ts);

        case 2
            cons{end+1} = poscon('range band r >= 50 m', false, ...
                @(P) o.rho_min - vecnorm(P(1:3, :), 2, 1), r.X, Tn, Xs, Ts);
            cons{end+1} = poscon('range band r <= 200 m', false, ...
                @(P) vecnorm(P(1:3, :), 2, 1) - o.rho_max, r.X, Tn, Xs, Ts);
            % The band describes the acquired NMC hold, not the acquisition
            % transient (which starts at 300 m, outside the band by design),
            % so also evaluate it over the final orbit only.
            mn = Tn >= Tn(end) - S.T;   ms = Ts >= Ts(end) - S.T;
            cons{end+1} = poscon('range band r <= 200 m (final orbit)', false, ...
                @(P) vecnorm(P(1:3, :), 2, 1) - o.rho_max, ...
                r.X(:, mn), Tn(mn), Xs(:, ms), Ts(ms));

        case 3
            cons{end+1} = poscon('half-space y >= 0', true, ...
                @(P) -P(2, :), r.X, Tn, Xs, Ts);
            alpha = o.los_half_angle;
            g_rad = @(P) sqrt(P(1, :).^2 + P(3, :).^2) - P(2, :) * tan(alpha);
            cons{end+1} = poscon('LoS cone (exact, radial excess)', true, ...
                g_rad, r.X, Tn, Xs, Ts);
            cons{end+1} = poscon('LoS cone (exact, perp. distance)', true, ...
                @(P) g_rad(P) * cos(alpha), r.X, Tn, Xs, Ts);
            % The 10-face inscribed polygon the QP really uses: strictly
            % tighter than the cone, so if the cone is clear the polygon
            % being clear at nodes is not by itself reassuring.
            M = 10;  ae = tan(alpha) * cos(pi / M);
            cons{end+1} = poscon('LoS cone (QP inscribed polygon)', true, ...
                @(P) polyg(P, M, ae), r.X, Tn, Xs, Ts);
    end

    for c = 1:numel(cons)
        q = cons{c};
        rec = struct();
        rec.task        = 'task2_intersample';
        rec.op          = op;
        rec.controller  = r.controller;
        rec.family      = r.family;
        rec.constraint  = q.name;
        rec.qp_enforced = q.qp;
        rec.units       = q.units;
        rec.n_substeps_per_interval = n_sub;
        rec.n_subgrid_points        = numel(q.g_sub);
        rec.max_violation_nodes   = q.max_n;
        rec.max_violation_subgrid = q.max_s;
        rec.t_at_max_violation_s  = q.t_s;
        rec.intersample_margin_loss = q.max_s - q.max_n;   % >0 => worse between nodes
        rec.frac_subgrid_violating  = mean(q.g_sub > 0);
        rec.frac_nodes_violating    = mean(q.g_nod > 0);
        if q.max_s > ROUNDOFF
            rec.violation_class = 'genuine';
        elseif q.max_s > 0
            rec.violation_class = 'roundoff';
        else
            rec.violation_class = 'none';
        end
        rec.violated = strcmp(rec.violation_class, 'genuine');
        % Extra readability for the range-type constraints.
        if contains(q.name, 'r >= 50') || contains(q.name, 'keep-out')
            rec.min_range_nodes_m   = o_rkos(op, S) - q.max_n;
            rec.min_range_subgrid_m = o_rkos(op, S) - q.max_s;
        else
            rec.min_range_nodes_m   = NaN;
            rec.min_range_subgrid_m = NaN;
        end
        records = push(records, rec);

        fprintf('%-3d %-29s %-31s %-4s %12.4e %12.4e %11.1f %9.4f\n', op, ...
            r.controller, q.name, mat2str(q.qp), q.max_n, q.max_s, q.t_s, ...
            rec.frac_subgrid_violating);
    end
end

gen = records(strcmp({records.violation_class}, 'genuine'));
rnd = records(strcmp({records.violation_class}, 'roundoff'));
fprintf('%s\n', repmat('-', 1, 118));
fprintf('TASK 2: %d/%d pairs violated beyond round-off; %d at round-off level only\n', ...
    numel(gen), numel(records), numel(rnd));
qpg = gen([gen.qp_enforced]);
fprintf('        QP-ENFORCED path constraints violated inter-sample: %d\n', numel(qpg));
fprintf('%s\n\n', repmat('=', 1, 118));
end

% ===========================================================================
function q = mkcon(name, qp, units, g_nod, t_nod, g_sub, t_sub)
q.name = name;  q.qp = qp;  q.units = units;
q.g_nod = g_nod;  q.g_sub = g_sub;
[q.max_n, ~]  = max(g_nod);
[q.max_s, is] = max(g_sub);
q.t_s = t_sub(min(is, numel(t_sub)));
if isempty(g_nod), q.max_n = -inf; end
end

function q = poscon(name, qp, fn, Xn, Tn, Xs, Ts)
q = mkcon(name, qp, 'm', fn(Xn), Tn, fn(Xs), Ts);
end

function g = polyg(P, M, ae)
g = -inf(1, size(P, 2));
for j = 0:M-1
    th = 2*pi*j / M;
    g  = max(g, cos(th)*P(1, :) + sin(th)*P(3, :) - ae*P(2, :));
end
end

function r = o_rkos(op, S)
switch op
    case 1, r = S.op1.r_KOS;
    case 2, r = S.op2.rho_min;
    otherwise, r = NaN;
end
end

function a = push(a, r)
if isempty(a), a = r; else, a(end+1) = r; end
end

function [Xs, T, node_err] = subgrid_propagate(Ac, Bc, X, U, dt, n_sub)
% Exact ZOH flow of the CWH dynamics on a uniform sub-grid.
n_ctrl = size(U, 2);
Ad_s = cell(1, n_sub);  Bd_s = cell(1, n_sub);
for i = 1:n_sub
    [Ad_s{i}, Bd_s{i}] = discretize(Ac, Bc, i * dt / n_sub);
end

M  = 1 + n_ctrl * n_sub;
Xs = zeros(6, M);
T  = zeros(1, M);
Xs(:, 1) = X(:, 1);

idx = 1;
for k = 1:n_ctrl
    xk = X(:, k);  uk = U(:, k);
    for i = 1:n_sub
        idx = idx + 1;
        Xs(:, idx) = Ad_s{i} * xk + Bd_s{i} * uk;
        T(idx)     = (k - 1) * dt + i * dt / n_sub;
    end
end

node_err = 0;
for k = 1:n_ctrl
    node_err = max(node_err, norm(Xs(:, 1 + k*n_sub) - X(:, k+1)));
end
end
