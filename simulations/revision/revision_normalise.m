function res = revision_normalise(X, U, t, dt, conv_step, target, dv, flags, ...
                                  dur_unit, dur_convention)
% revision_normalise — common record for every Op-1/Op-3 closed-loop run.
%
% Two duration conventions are recorded because the published paper table is
% not consistent between operations:
%   'tvec'  -> t_vec(conv_step) = (conv_step-1)*dt   (used by the Op-1 column)
%   'steps' -> conv_step*dt                          (used by the Op-3 column)
res.X  = X;
res.U  = U;
res.t  = t;
res.dt = dt;
res.dv_ms      = dv;
res.conv_step  = conv_step;
res.converged  = ~isnan(conv_step);
res.n_steps_simulated = size(X, 2) - 1;

if res.converged
    res.duration_s_tvec  = (conv_step - 1) * dt;
    res.duration_s_steps = conv_step * dt;
else
    res.duration_s_tvec  = NaN;
    res.duration_s_steps = NaN;
end
switch dur_convention
    case 'tvec',  res.duration_s = res.duration_s_tvec;
    case 'steps', res.duration_s = res.duration_s_steps;
    otherwise,    error('unknown duration convention %s', dur_convention);
end
res.duration_convention = dur_convention;
res.duration_unit       = dur_unit;
switch dur_unit
    case 'h',   res.duration_value = res.duration_s / 3600;
    case 'min', res.duration_value = res.duration_s / 60;
    otherwise,  res.duration_value = res.duration_s;
end

if isempty(target)
    res.term_err_6state_m = NaN;
    res.term_err_pos_m    = NaN;
else
    res.term_err_6state_m = norm(X(:, end)      - target);
    res.term_err_pos_m    = norm(X(1:3, end)    - target(1:3));
end

% The control loop breaks BEFORE solving at the converged step, so the final
% flag entry is never written — exclude it.
n_ctrl = max(1, size(X, 2) - 1);
n_chk  = min(numel(flags), n_ctrl);
res.qp_all_optimal = all(flags(1:n_chk) == 1);
end
