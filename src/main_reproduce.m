% Rolling Max-Pressure emergency-vehicle priority control for successive signalized intersections
% Companion code for manuscript IJIT-D-26-01237 (Major Revision)
%
% Main entry point. Run from MATLAB with:  addpath(src); main_reproduce
% All random arrival streams and EV entry times are shared across methods and seeds
% (see data/arrivals/arr.mat and scripts/generate_arrivals.py).
%
% Key settings (unified across all demand levels):
%   beta_pre = 0.25, beta_act = 5.0, S_pre = 350 m, tau_pre = 25 s,
%   S_act = 100 m, tau_act = 10 s, P_min = 0.1, M_rb = 50,
%   L_clear = 3 s (2 s yellow + 1 s all-red), g_min = 7 s,
%   g_max_normal = 30 s, g_max_emerg = 60 s, T_total = 2000 s, dt = 1 s, 20 seeds.
%
% Requirements: MATLAB R2018b or later. No third-party MATLAB toolboxes needed.
clear; clc; close all;

src_dir = fileparts(mfilename('fullpath'));
repo_root = fileparts(src_dir);
data_file = fullfile(repo_root, 'data', 'arrivals', 'arr.mat');
out_dir = fullfile(repo_root, 'results');
if ~exist(data_file, 'file')
    error('Missing %s. Run: python scripts/generate_arrivals.py', data_file);
end
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% ==================== 1. Simulation horizon and unified control parameters ====================
seed_list = 1:20;
n_seed = length(seed_list);
T_total = 2000;
dt = 1;

flow_scenes = {
    struct('name','Low-L', 'wbt',600, 'wbl',100, 'sbt',350, 'sbl',80), ...
    struct('name','Medium-M', 'wbt',850, 'wbl',150, 'sbt',550, 'sbl',120), ...
    struct('name','High-H', 'wbt',1050, 'wbl',180, 'sbt',700, 'sbl',150)
};
n_flow = length(flow_scenes);

methods = {'Base_MP', 'RB_EVP', 'RB_EVP_60', 'Std_Preempt', 'Proposed', ...
    'Ablation_NoPre', 'Ablation_OverEarlyPre', 'Ablation_WeakPre', ...
    'Ablation_SingleLevel', 'Ablation_NoDynGreen'};
method_names = {'Base-MP', 'RB-EVP (30s)', 'RB-EVP (60s)', 'Std-Preempt', 'Proposed', ...
    'No-Pre', 'Over-Early-Pre', 'Weak-Pre', 'Single-Level', 'No-DynGreen'};
n_methods = length(methods);

% Unified control parameters (identical for all demand levels)
beta_pre_uni = 0.25;
beta_act_uni = 5.0;
S_pre_uni = 350;
tau_pre_uni = 25;
S_act = 100;
tau_act = 10;
M_rb = 50;
E_e = 1.0;
P_min = 0.1;

% Corridor geometry and NEMA dual-ring / dual-barrier constraints
x_q = [0, 450, 900, 1350];
n_inter = length(x_q);
link_time = 32;
lanes = [1, 1, 1, 2, 1, 1, 1, 2];
C_i = lanes * (1800 / 3600);
N_cap_in = (200 / 7.5) * lanes;
N_cap_out = (200 / 7.5) * 2 * ones(1, 4);
phase_to_exit = [3, 4, 4, 3, 2, 1, 1, 2];
Barrier1 = [1, 2, 5, 6];
Barrier2 = [3, 4, 7, 8];
b_lanes_sum = [sum(lanes(Barrier1)), sum(lanes(Barrier2))];
pairs_B1 = [1, 2; 5, 6];
pairs_B2 = [3, 4; 7, 8];

g_min = 7;
g_max_normal = 30;
g_max_emerg = 60;
L_clear = 3;   % 2 s yellow + 1 s all-red

V_e = 50 / 3.6;
x_veh_start = -600;
v_min = 1;
emg_phase = 4;

% Pre-generated shared arrival streams and EV entry times (identical across methods)
S = load(data_file);
t_start_list = zeros(1, n_seed);
base_arr_cell = cell(n_flow, n_seed);
init_q_cell = cell(n_flow, 1);
for f = 1:n_flow
    sc = flow_scenes{f};
    arr_rate = [sc.sbl, sc.sbl, sc.wbl, sc.wbt, sc.sbt, sc.sbt, sc.wbl, sc.wbt] / 3600;
    init_q_cell{f} = arr_rate * 30;
    A = S.(sprintf('arr%d', f));      % (n_seed, T_total, n_inter, 8)
    TS = S.(sprintf('tstart%d', f));  % (n_seed,)
    for s = 1:n_seed
        t_start_list(s) = TS(s);
        base_arr_cell{f, s} = permute(squeeze(A(s, :, :, :)), [2, 3, 1]);  % (n_inter, 8, T_total)
    end
end

% ==================== 2. Main simulation loop and CSV export ====================
fid = fopen(fullfile(out_dir, 'main_summary_20seeds.csv'), 'w', 'n', 'UTF-8');
fid600 = fopen(fullfile(out_dir, 'post600_window_20seeds.csv'), 'w', 'n', 'UTF-8');
fid_seed = fopen(fullfile(out_dir, 'per_seed_20seeds.csv'), 'w', 'n', 'UTF-8');
fprintf(fid600, 'Demand,Method,AD600_mean,AD600_ci95,AD600_noEV_mean,AD600_noEV_ci95,dAD600_mean,dAD600_ci95,INCQ600_mean,INCQ600_ci95,dAD300_mean,dAD300_ci95\n');
fprintf(fid, 'Demand,Method,TT_mean,TT_ci95,WT_mean,WT_ci95,ST_mean,ST_ci95,AD_mean,AD_ci95,MQ_mean,MQ_ci95,dPost300_mean,dPost300_ci95,RT_mean,RT_ci95,RT_median\n');
fprintf(fid_seed, 'Demand,Method,Seed,TT,WT,ST,AD,MQ,dPost300,RT,AD600,AD600_noEV,dAD600,INCQ600\n');

for f = 1:n_flow
    fprintf('\n===== Demand scenario: %s =====\n', flow_scenes{f}.name);
    init_q = init_q_cell{f};

    % No-EV baseline (same seed and arrival stream)
    base_no_ev = cell(1, n_seed);
    for s = 1:n_seed
        base_no_ev{s} = run_sim_v3('Base_MP', base_arr_cell{f,s}, init_q, t_start_list(s), false, [], ...
            x_q, lanes, phase_to_exit, C_i, N_cap_in, N_cap_out, link_time, T_total, dt, ...
            V_e, x_veh_start, v_min, S_act, S_pre_uni, tau_act, tau_pre_uni, E_e, ...
            beta_act_uni, beta_pre_uni, M_rb, g_min, g_max_normal, g_max_emerg, L_clear, P_min, ...
            Barrier1, Barrier2, b_lanes_sum, pairs_B1, pairs_B2, emg_phase);
    end

    for m = 1:n_methods
        TT = zeros(1, n_seed); WT = zeros(1, n_seed); ST = zeros(1, n_seed);
        AD = zeros(1, n_seed); MQ = zeros(1, n_seed); RT = zeros(1, n_seed);
        dP300 = zeros(1, n_seed);
        dP600 = zeros(1, n_seed); AD600 = zeros(1, n_seed); AD600_0 = zeros(1, n_seed); INCQ600 = zeros(1, n_seed);

        for s = 1:n_seed
            r0 = base_no_ev{s};
            r1 = run_sim_v3(methods{m}, base_arr_cell{f,s}, init_q, t_start_list(s), true, r0.avg_q_series, ...
                x_q, lanes, phase_to_exit, C_i, N_cap_in, N_cap_out, link_time, T_total, dt, ...
                V_e, x_veh_start, v_min, S_act, S_pre_uni, tau_act, tau_pre_uni, E_e, ...
                beta_act_uni, beta_pre_uni, M_rb, g_min, g_max_normal, g_max_emerg, L_clear, P_min, ...
                Barrier1, Barrier2, b_lanes_sum, pairs_B1, pairs_B2, emg_phase);

            TT(s) = r1.travel_time; WT(s) = r1.wait_time; ST(s) = r1.stop_times;
            AD(s) = r1.avg_delay; MQ(s) = r1.max_queue; RT(s) = r1.recovery_time;
            t_out = floor(r1.t_out_veh(end));
            idx3 = t_out : min(T_total, t_out + 299);
            d1 = sum(r1.delay_inc(idx3)) / max(sum(r1.arr_inc(idx3)), 1);
            d0 = sum(r0.delay_inc(idx3)) / max(sum(r0.arr_inc(idx3)), 1);
            dP300(s) = d1 - d0;
            idx6 = t_out : min(T_total, t_out + 599);
            a6_1 = sum(r1.delay_inc(idx6)) / max(sum(r1.arr_inc(idx6)), 1);
            a6_0 = sum(r0.delay_inc(idx6)) / max(sum(r0.arr_inc(idx6)), 1);
            AD600(s) = a6_1; AD600_0(s) = a6_0;
            dP600(s) = a6_1 - a6_0;
            INCQ600(s) = sum(r1.delay_inc(idx6) - r0.delay_inc(idx6)) * dt;
        fprintf(fid_seed, '%s,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n', ...
            flow_scenes{f}.name, method_names{m}, s, ...
            TT(s), WT(s), ST(s), AD(s), MQ(s), dP300(s), RT(s), ...
            AD600(s), AD600_0(s), dP600(s), INCQ600(s));
        end

        ci = @(x) 1.96 * std(x) / sqrt(n_seed);
        fprintf('  %-15s | TT=%5.1f+/-%4.1f | WT=%4.1f+/-%4.1f | ST=%.2f+/-%.2f | AD=%6.2f | dP300=%5.2f | RT=%4.1f\n', ...
            method_names{m}, avg_local(TT), ci(TT), avg_local(WT), ci(WT), avg_local(ST), ci(ST), avg_local(AD), avg_local(dP300), avg_local(RT));
        fprintf(fid, '%s,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n', ...
            flow_scenes{f}.name, method_names{m}, ...
            avg_local(TT), ci(TT), avg_local(WT), ci(WT), avg_local(ST), ci(ST), ...
            avg_local(AD), ci(AD), avg_local(MQ), ci(MQ), avg_local(dP300), ci(dP300), ...
            avg_local(RT), ci(RT), median(RT));
        fprintf(fid600, '%s,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n', ...
            flow_scenes{f}.name, method_names{m}, ...
            avg_local(AD600), ci(AD600), avg_local(AD600_0), ci(AD600_0), ...
            avg_local(dP600), ci(dP600), avg_local(INCQ600), ci(INCQ600), ...
            avg_local(dP300), ci(dP300));
    end
end
fclose(fid);
fclose(fid600);
fclose(fid_seed);
fprintf('\nSimulation finished. Results saved to %s\n', out_dir);

% ==================== 3. Core simulation function ====================

function y = avg_local(x)
    y = sum(x(:)) / numel(x);
end
