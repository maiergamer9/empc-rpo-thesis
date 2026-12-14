function runs = revision_append_matched(S, runs, cmp)
% revision_append_matched — re-run the duration-matched baselines and append
% their trajectories, so the Task-2 inter-sample check also covers the baseline
% rows that would be new in the revised paper table.
seen = [];
for m = cmp.matched
    s = m.matched_R_scale_s;
    if isnan(s) || any(seen == s + 1e6*m.op), continue; end
    seen(end+1) = s + 1e6*m.op; %#ok<AGROW>

    lbl = sprintf('Duration-matched baseline (s=%.0e)', s);
    switch m.op
        case 1
            [~, Ps] = lqr_controller(S.op1.Ad, S.op1.Bd, S.Q_dare, s*eye(3));
            r = revision_exec_op1(S, struct('Q', S.Q_dare, 'R', s*eye(3), 'P', Ps), ...
                                  struct('use_avg_power', true, 'use_terminal_ball', false));
        case 2
            r = revision_exec_op2_track(S, eye(6), s*eye(3));
        case 3
            [~, Ps] = lqr_controller(S.op3.Ad, S.op3.Bd, S.Q_dare, s*eye(3));
            r = revision_exec_op3(S, struct('Q', S.Q_dare, 'R', s*eye(3), 'P', Ps), ...
                                  struct('use_passive_safety', false));
    end
    runs(end+1) = struct('op', m.op, 'controller', lbl, 'family', 'baseline', ...
                         'X', r.X, 'U', r.U, 't', r.t, 'dt', r.dt); %#ok<AGROW>
end
end
