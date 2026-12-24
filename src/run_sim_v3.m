% Core simulation: rolling Max-Pressure with NEMA dual-ring / dual-barrier constraints,
% two-stage EV pressure adjustment (Z=1 pre-coordination, Z=2 active priority),
% dynamic maximum-green extension and 3 s clearance interval.
% Called by main_reproduce.m; do not run this file directly.
function out = run_sim_v3(method, base_arr, init_q, t_emerg, has_emergency, Q0_series, ...
    x_q, lanes, phase_to_exit, C_i, N_cap_in, N_cap_out, link_time, T_total, dt, ...
    V_e, x_veh_start, v_min, S_act, S_pre, tau_act, tau_pre, E_e, ...
    beta_act, beta_pre, M_rb, g_min, g_max_normal, g_max_emerg, L_clear, P_min, ...
    Barrier1, Barrier2, b_lanes_sum, pairs_B1, pairs_B2, emg_phase)

n_inter = length(x_q);
use_layer = true; use_pre = true; use_dyn_green = true;
is_rb = false; is_std_preempt = false;

switch method
    case 'Base_MP'
        use_layer = false; use_pre = false; use_dyn_green = false;
    case 'RB_EVP'
        is_rb = true; use_pre = false; use_dyn_green = false;
    case 'RB_EVP_60'
        is_rb = true; use_pre = false; use_dyn_green = true;
    case 'Std_Preempt'
        is_std_preempt = true; use_pre = false; use_dyn_green = true;
    case 'Proposed'
% All layers enabled by default (Proposed)
    case 'Ablation_NoPre'
        use_pre = false;
    case 'Ablation_OverEarlyPre'
        S_pre = 800; tau_pre = 58;
    case 'Ablation_WeakPre'
        beta_pre = 0.05;
    case 'Ablation_SingleLevel'
        beta_pre = beta_act;
    case 'Ablation_NoDynGreen'
        use_dyn_green = false;
end

ev_pair = [3, 4];
N = repmat(init_q, n_inter, 1);
N_out = zeros(n_inter, 4);
trans_buffer = zeros(n_inter, T_total + link_time + 10);

current_barrier = ones(n_inter, 1);
green_pair = repmat(pairs_B1(1,:), n_inter, 1);
green_timer = zeros(n_inter, 1);
clear_timer = zeros(n_inter, 1);
pending_barrier = ones(n_inter, 1);
pending_pair = repmat(pairs_B1(1,:), n_inter, 1);

x_veh = x_veh_start; v_veh = 0; prev_v = 0;
t_out_veh = inf(1, n_inter);
inter_wait = zeros(1, n_inter);
n_stops = 0;

total_arr = 0; total_delay = 0;
all_avg_q = zeros(T_total, 1);
all_max_q = zeros(T_total, 1);
delay_inc = zeros(T_total, 1);
arr_inc = zeros(T_total, 1);

for t = 1:T_total
    arrivals = base_arr(:,:,t);
    arrivals(:,4) = arrivals(:,4) + trans_buffer(:, t);
    total_arr = total_arr + sum(arrivals(:));

% Discharge is zero during clearance interval
    out_flow = zeros(n_inter, 8);
    for k = 1:n_inter
        if clear_timer(k) <= 0
            for m = green_pair(k,:)
                out_flow(k, m) = min(N(k, m), C_i(m) * dt);
            end
        end
    end

    for k = 1:n_inter
        if clear_timer(k) <= 0
            for m = green_pair(k,:)
                if out_flow(k, m) > 0
                    e = phase_to_exit(m);
                    N_out(k, e) = max(0, 0.9 * N_out(k, e) + 0.5 * out_flow(k, m));
                end
            end
        end
    end

    N = max(N + arrivals - out_flow, 0);
    total_delay = total_delay + sum(N(:));
    all_avg_q(t) = avg_local(N(:));
    all_max_q(t) = max(N(:));
    delay_inc(t) = sum(N(:));
    arr_inc(t) = sum(arrivals(:));

    for k = 1:n_inter-1
        trans_buffer(k+1, t + link_time) = trans_buffer(k+1, t + link_time) + 0.85 * out_flow(k, 4);
    end

% Emergency state classification (Z = 0, 1, 2)
    Z = zeros(n_inter, 1);
    if has_emergency && t >= t_emerg && use_layer
        for k = 1:n_inter
            if x_veh < x_q(k) + 5
                d = max(0, x_q(k) - x_veh);
                tau = d / max(V_e, v_min);
                if use_pre
                    if d <= S_pre || tau <= tau_pre, Z(k) = 1; end
                    if d <= S_act || tau <= tau_act, Z(k) = 2; end
                elseif is_std_preempt
                    if d <= S_act, Z(k) = 2; end
                else
                    if d <= S_act || tau <= tau_act, Z(k) = 2; end
                end
            end
        end
    end

% EV kinematics (stops before stop line on red or during clearance)
    if has_emergency && t >= t_emerg
        next_k = find(x_veh < x_q + 5, 1);
        if isempty(next_k)
            v_veh = V_e; x_veh = x_veh + V_e * dt;
        else
            d_stop = x_q(next_k) - x_veh;
            is_green = (clear_timer(next_k) <= 0) && any(green_pair(next_k,:) == emg_phase);
            if d_stop <= 30 && ~is_green
                v_veh = 0;
                inter_wait(next_k) = inter_wait(next_k) + dt;
            else
                v_veh = V_e;
            end
            x_veh = x_veh + v_veh * dt;
            if x_veh >= x_q(next_k) + 5 && isinf(t_out_veh(next_k))
                t_out_veh(next_k) = t;
            end
        end
        if v_veh == 0 && prev_v > 0, n_stops = n_stops + 1; end
        prev_v = v_veh;
    else
        v_veh = 0; prev_v = 0;
    end

% Signal control update (3 s clearance and within-barrier phase-group switching)
    for k = 1:n_inter
        if clear_timer(k) > 0
            clear_timer(k) = clear_timer(k) - dt;
            if clear_timer(k) <= 0
                clear_timer(k) = 0;
                current_barrier(k) = pending_barrier(k);
                green_pair(k,:) = pending_pair(k,:);
                green_timer(k) = 0;
            end
            continue;
        end

        DP_base = zeros(8, 1);
        for m = 1:8
            DP_base(m) = N(k, m)/N_cap_in(m) - N_out(k, phase_to_exit(m))/N_cap_out(phase_to_exit(m));
        end
        DP_pos = max(DP_base, 0);
        P_base = max(avg_local(DP_pos), P_min);
        DP_corr = DP_pos;

        if use_layer && Z(k) > 0
            d = max(0, x_q(k) - x_veh);
            if is_rb
                Phi = M_rb;
            elseif is_std_preempt
                Phi = 1e6;
            elseif Z(k) == 2
                omega = min(3, 1 + (S_act - d)/S_act + 0.5*E_e);
                Phi = beta_act * P_base * omega;
            else
                omega = max(0.1, 1 + (S_pre - d)/S_pre + 0.3*E_e);
                Phi = beta_pre * P_base * omega;
            end
            DP_corr(Barrier2) = DP_corr(Barrier2) + Phi;
        end

        P_B1 = sum(DP_corr(Barrier1)) / b_lanes_sum(1);
        P_B2 = sum(DP_corr(Barrier2)) / b_lanes_sum(2);
        if is_std_preempt && Z(k) > 0
            target_barrier = 2;
        else
            target_barrier = 2;
            if P_B1 > P_B2, target_barrier = 1; end
        end

        if target_barrier == 1
            if sum(DP_corr(pairs_B1(1,:))) >= sum(DP_corr(pairs_B1(2,:)))
                target_pair = pairs_B1(1,:);
            else
                target_pair = pairs_B1(2,:);
            end
        else
            if use_layer && Z(k) > 0
                target_pair = ev_pair;
            elseif sum(DP_corr(pairs_B2(1,:))) >= sum(DP_corr(pairs_B2(2,:)))
                target_pair = pairs_B2(1,:);
            else
                target_pair = pairs_B2(2,:);
            end
        end

% Extend maximum green to 60 s only when EV phase group [3,4] is green and Z(k)>0
        ev_is_green = any(green_pair(k,:) == emg_phase);
        g_max = g_max_normal;
        if use_dyn_green && Z(k) > 0 && ev_is_green
            g_max = g_max_emerg;
        end

        do_switch = false;
        next_b = current_barrier(k);
        next_p = green_pair(k,:);

        if green_timer(k) >= g_max
            do_switch = true;
            next_b = 3 - current_barrier(k);
            if next_b == 1
                if sum(DP_corr(pairs_B1(1,:))) >= sum(DP_corr(pairs_B1(2,:)))
                    next_p = pairs_B1(1,:);
                else
                    next_p = pairs_B1(2,:);
                end
            else
                if use_layer && Z(k) > 0
                    next_p = ev_pair;
                elseif sum(DP_corr(pairs_B2(1,:))) >= sum(DP_corr(pairs_B2(2,:)))
                    next_p = pairs_B2(1,:);
                else
                    next_p = pairs_B2(2,:);
                end
            end
        elseif green_timer(k) >= g_min && (target_barrier ~= current_barrier(k) || any(target_pair ~= green_pair(k,:)))
            do_switch = true;
            next_b = target_barrier;
            next_p = target_pair;
        end

        if do_switch
            if L_clear > 0
                clear_timer(k) = L_clear;
                pending_barrier(k) = next_b;
                pending_pair(k,:) = next_p;
            else
                current_barrier(k) = next_b;
                green_pair(k,:) = next_p;
                green_timer(k) = 0;
            end
        else
            green_timer(k) = green_timer(k) + dt;
        end
    end
end

out = struct();
out.travel_time = has_emergency * (t_out_veh(end) - t_emerg);
out.wait_time = has_emergency * sum(inter_wait);
out.stop_times = n_stops;
out.avg_delay = total_delay / max(total_arr, 1);
out.max_queue = max(all_max_q);   % Maximum queue over the whole simulation
out.avg_q_series = all_avg_q;
out.delay_inc = delay_inc;
out.arr_inc = arr_inc;
out.t_out_veh = t_out_veh;
out.recovery_time = 0;
if has_emergency && ~isempty(Q0_series) && isfinite(t_out_veh(end))
    dQ = max(all_avg_q - Q0_series, 0);
    after_dQ = dQ(floor(t_out_veh(end)):end);
    idx = find(after_dQ < 0.1, 1);
    if ~isempty(idx), out.recovery_time = idx - 1; else, out.recovery_time = length(after_dQ); end
end
end


function y = avg_local(x)
    y = sum(x(:)) / numel(x);
end
