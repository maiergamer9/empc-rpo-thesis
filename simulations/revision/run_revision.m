% run_revision.m — regenerates every number in the NMPC-2027 revision.
%
%   Task 0  reproduce the published table (gate)
%   Task 1  fuel-weighted baseline sweep + duration-matched comparison
%   Task 2  inter-sample path-constraint check
%   Task 3  exact l1 propellant cost on Op 3
%
% Outputs
%   results/revision_results.json   machine-readable, one record per run
%   results/SUMMARY.md              human summary
%   results/revision_*.mat          trajectories (not committed)
%
% Usage:  setup; run_revision
%
% Everything here is deterministic (quadprog/linprog on fixed data, no random
% initialisation); the seed is fixed anyway so the run is bit-reproducible.

clear; clc;
rng(0, 'twister');

script_dir = fileparts(mfilename('fullpath'));
root_dir   = fullfile(script_dir, '..', '..');
res_dir    = fullfile(root_dir, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end

t_start = tic;
S = revision_setup();

%% ---------------------------------------------------------------- Task 0
[rec0, runs] = revision_task0(S);
gate_pass = all(strcmp({rec0.verdict}, 'reproduced'));
if ~gate_pass
    warning('run_revision:gate', ...
        ['TASK 0 GATE DID NOT PASS — Tasks 1 and 2 are still computed so the ' ...
         'deviations can be inspected, but no number below should be trusted ' ...
         'until the gate is resolved.']);
end

%% ---------------------------------------------------------------- Task 1
[rec1, cmp_brief, cmp_ext] = revision_task1(S, rec0);

%% Add the duration-matched baselines to the Task-2 check.
% These are candidate new paper rows, so their constraint behaviour matters as
% much as that of the published controllers.
runs = revision_append_matched(S, runs, cmp_ext);

%% ---------------------------------------------------------------- Task 3
% Ordered before Task 2 so the exact-l1 run is also constraint-checked.
[rec3, run_l1] = revision_task3(S);
runs(end+1) = run_l1;

%% ---------------------------------------------------------------- Task 2
rec2 = revision_task2(S, runs, 200);

%% ---------------------------------------------------------------- Export
out = struct();
out.metadata = struct( ...
    'generated',        char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
    'generator',        'simulations/revision/run_revision.m', ...
    'git_branch',       'nmpc2027-revision', ...
    'rng_seed',         0, ...
    'matlab_version',   version, ...
    'task0_gate_pass',  gate_pass, ...
    'units', struct('delta_v', 'm/s', 'position', 'm', 'time', 's', ...
                    'acceleration', 'm/s^2', 'duration_op1', 'h', ...
                    'duration_op2', 'orbits', 'duration_op3', 'min'), ...
    'operations', struct( ...
        'op1', 'far-range closing, 10 km V-bar hold -> 300 m handover box, dt=120 s, N=20', ...
        'op2', 'acquisition of a 2:1 NMC, radial semi-axis 75 m, dt=T/92, N=92 (baseline N=20)', ...
        'op3', 'final docking, 150 m -> <1 m inside a 30 deg LoS cone, dt=10 s, N=24'), ...
    'delta_v_definition', 'sum(norm(u_k,2))*dt, evaluated a posteriori', ...
    'notes', { { ...
        'Task 0 verdict = computed value rounds to the published figure at its quoted precision, and step counts match exactly.'
        'The published duration column uses (k-1)*dt for Op 1 but k*dt for Op 3; both are recorded as duration_s_tvec / duration_s_steps.'
        'The published terminal column is the 6-state norm for Op 1 but position-only for Op 3; both are recorded.'
        'Task 1 recomputes the baseline terminal cost as DARE(Q, s*I3) so stage and terminal cost stay consistent as s varies.'
        'Task 1 extends the s-grid beyond the range the brief requested, because Delta-v was still falling at the requested upper end.'
        'Op 2 Delta-v is a 6-orbit total (the published accounting), not a to-convergence total; the simulation window is therefore held at 6 orbits while capture is required within 4.'
        'Task 2 sub-grid is the exact ZOH flow, so it carries no integration error; node-vs-subgrid differences are pure inter-sample effects.'} });

out.task0_reproduction      = rec0;
out.task1_baseline_sweep    = rec1;
out.task1_comparison_brief_grid    = cmp_brief;
out.task1_comparison_extended_grid = cmp_ext;
out.task2_intersample       = rec2;
out.task3_exact_l1          = rec3;

json_path = fullfile(res_dir, 'revision_results.json');
fid = fopen(json_path, 'w');
fprintf(fid, '%s', jsonencode(out, 'PrettyPrint', true));
fclose(fid);
fprintf('Wrote %s\n', json_path);

save(fullfile(res_dir, 'revision_task0_runs.mat'), 'rec0', 'runs', '-v7.3');
save(fullfile(res_dir, 'revision_task1.mat'), 'rec1', 'cmp_brief', 'cmp_ext', '-v7.3');
save(fullfile(res_dir, 'revision_task2.mat'), 'rec2', '-v7.3');
save(fullfile(res_dir, 'revision_task3.mat'), 'rec3', '-v7.3');

revision_write_summary(fullfile(res_dir, 'SUMMARY.md'), S, rec0, rec1, ...
                       cmp_brief, cmp_ext, rec2, gate_pass, rec3);

fprintf('\nrun_revision complete in %.1f min\n', toc(t_start)/60);
