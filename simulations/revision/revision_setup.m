function S = revision_setup()
% revision_setup — shared plant/cost/parameter setup for the NMPC-2027 revision.
%
% Single source of truth for everything the revision tasks need, transcribed
% from the three published scenario scripts:
%   Op 1 <- simulations/adrios/sim_scenario4_closing.m   (far-range closing)
%   Op 2 <- simulations/adrios/sim_scenario2_flyaround.m (NMC acquisition)
%   Op 3 <- simulations/adrios/sim_scenario1_docking.m   (final docking)
%
% Transcription is self-verifying: Task 0 re-runs the published configurations
% built from this struct and compares against the paper table, so a transcription
% error shows up as a Task 0 failure rather than silently propagating.

constants;   % mu, T, n, ...

S.T = T;
S.n = n;

%% CWH continuous-time plant (shared by all operations)
Ac = [0      0     0    1     0    0  ;
      0      0     0    0     1    0  ;
      0      0     0    0     0    1  ;
      3*n^2  0     0    0     2*n  0  ;
      0      0     0   -2*n   0    0  ;
      0      0    -n^2  0     0    0 ];
Bc = [zeros(3,3); eye(3)];
S.Ac = Ac;
S.Bc = Bc;

%% Shared LQR design weights (Ops 1 and 3 baselines; also the CLF terminal cost)
S.Q_dare = diag([1e-2, 1e-2, 1e-2, 1e0, 1e0, 1e0]);
S.R_dare = 1e4 * eye(3);          % = s * I3 with s = 1e4 (published)
S.R_eco  = eye(3);

% ---------------------------------------------------------------- Op 1
o.dt      = 120;
o.N       = 20;
o.x0      = [0; 10000; 0; 0; 0; 0];
o.x_switch = [0; 300; 0; 0; 0; 0];
o.u_max   = 1e-2;
o.r_KOS   = 50;
o.P_avail = 1e-5;
o.rho_c   = 1e-11;
o.t_final = 5 * T;                % published cap (7.70 h) — exceeds the 6 h
                                  % minimum asked for in the revision brief
o.conv_tol = 50;                  % hard-coded in run_closing: ||x-x_switch||<50 m
[o.Ad, o.Bd] = discretize(Ac, Bc, o.dt);
[~, o.P_clf] = lqr_controller(o.Ad, o.Bd, S.Q_dare, S.R_dare);
o.target   = o.x_switch;
o.dur_unit = 'h';
% The published Op-1 duration column is t_vec(conv_step) = (k-1)*dt.
o.dur_convention = 'tvec';
S.op1 = o;

% ---------------------------------------------------------------- Op 2
clear o
o.P_per  = 92;                    % steps per orbital period
o.dt     = T / o.P_per;
o.N      = o.P_per;               % economic horizon = one full period
o.N_track = 20;                   % baseline horizon (QP conditioning)
o.u_max  = 1e-2;
o.b_nmc  = 75;                    % [m] radial semi-axis of the 2:1 NMC
o.x0     = [0; 300; 0; 0; 0; 0];  % V-bar hold
o.n_sim  = 6 * o.P_per;           % published simulation window (6 orbits)
o.eps_r5 = 1e-4;
o.cap_tol = 5;                    % [m] sustained phase error = captured
o.rho_min = 50;
o.rho_max = 200;
[o.Ad, o.Bd] = discretize(Ac, Bc, o.dt);

% Prescribed periodic orbit Pi*: IC on the NMC manifold, propagated by Ad.
o.x_star = zeros(6, o.P_per);
o.x_star(:, 1) = [o.b_nmc; 0; 0; 0; -2*n*o.b_nmc; 0];
for k = 1:o.P_per-1
    o.x_star(:, k+1) = o.Ad * o.x_star(:, k);
end
assert(norm(o.Ad * o.x_star(:, end) - o.x_star(:, 1)) < 1e-6, ...
    'Pi* does not close under Ad — check dt and P');

% Condensed prediction matrices over the economic horizon N = P
nx = 6; nu = 3; N2 = o.N;
Sx = zeros(nx*N2, nx);  Su = zeros(nx*N2, nu*N2);
Ad_pow = eye(nx);
for i = 1:N2
    Ad_pow = Ad_pow * o.Ad;
    Sx((i-1)*nx+1 : i*nx, :) = Ad_pow;
    for j = 1:i
        Su((i-1)*nx+1 : i*nx, (j-1)*nu+1 : j*nu) = o.Ad^(i-j) * o.Bd;
    end
end
pos_idx = zeros(1, 3*N2);
for ki = 1:N2
    pos_idx((ki-1)*3+1 : ki*3) = (ki-1)*6+1 : (ki-1)*6+3;
end
m.A_d = o.Ad;  m.B_d = o.Bd;  m.Sx = Sx;  m.Su = Su;
m.Sx_pos_all = Sx(pos_idx, :);  m.Su_pos_all = Su(pos_idx, :);
m.H = 2 * eye(3*N2);  m.f_vec = zeros(3*N2, 1);
m.A_u = [eye(3*N2); -eye(3*N2)];  m.b_u = o.u_max * ones(6*N2, 1);
o.matrices = m;

% Run-5 variant: augmented periodic stage cost l = ||u||^2 + eps*||x - x*_k||^2
Qbar = kron(eye(N2), o.eps_r5 * eye(6));
m5 = m;
m5.H         = (2 * (Su' * Qbar * Su + eye(3*N2)) + ...
                (2 * (Su' * Qbar * Su + eye(3*N2)))') / 2;
m5.F_mat     = 2 * Su' * Qbar * Sx;
m5.f_ref_mat = -2 * Su' * Qbar;
o.matrices_r5 = m5;

o.params_base = struct('rho_min', o.rho_min, 'rho_max', o.rho_max, ...
    'u_max', o.u_max, 'N', o.N, 'P', o.P_per, 'n', n, 'dt', o.dt, ...
    'n_sim', o.n_sim);
o.target   = [];
o.dur_unit = 'orbits';
o.dur_convention = 'capture';
S.op2 = o;

% ---------------------------------------------------------------- Op 3
clear o
o.dt       = 10;
o.N        = 24;
o.x0       = [0; 150; 0; 0; 0; 0];
o.x_dock   = zeros(6, 1);
o.u_max    = 1e-2;
o.r_KOS    = 5;
o.N_safe   = 554;
o.t_final  = 1.5 * T;             % published cap (2.31 h) — exceeds the 60 min
                                  % minimum asked for in the revision brief
o.los_half_angle = pi/6;
o.conv_tol = 1.0;                 % [m] position error
[o.Ad, o.Bd] = discretize(Ac, Bc, o.dt);
[~, o.P_clf] = lqr_controller(o.Ad, o.Bd, S.Q_dare, S.R_dare);
o.target   = o.x_dock;
o.dur_unit = 'min';
% The published Op-3 duration column is conv_step*dt (one step more than Op 1).
o.dur_convention = 'steps';
S.op3 = o;
end
