%% Fault-Tolerant Multi-UAV Swarm Simulation (Leader Loss at t = 6s)
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

N_uav = 5;
dt = 0.02;
t  = 0:dt:15.0;
K  = numel(t);

offsets = [
     0.0,  0.0, 0.0;
    -1.5,  1.5, 0.0;
    -1.5, -1.5, 0.0;
    -3.0,  3.0, 0.0;
    -3.0, -3.0, 0.0
];

adj_nom = ones(N_uav) - eye(N_uav);
active_mask = true(N_uav, 1);
leader_id = 1;

pos = [-1, 0.5, 0.5; -2.5, 2.5, 0.2; -2, -2.5, 0.8; -4, 4, 0.4; -4.5, -3.5, 0.6];
vel = zeros(N_uav, 3);
pos_hist = nan(N_uav, 3, K);

for k = 1:K
    tk = t(k);

    % Simulate UAV 1 (initial leader) failure at t >= 6.0 s
    if tk >= 6.0 && active_mask(1)
        active_mask(1) = false;
        [leader_id, active_mask, adj_curr] = leader_election(active_mask, adj_nom, leader_id);
        fprintf('t = %.2fs: Leader 1 lost! Re-elected UAV %d as new leader.\n', tk, leader_id);
    else
        [~, ~, adj_curr] = leader_election(active_mask, adj_nom, leader_id);
    end

    v_leader_pos = [3.0*cos(0.3*tk), 3.0*sin(0.3*tk), 1.5 + 0.15*tk];
    v_leader_vel = [-0.9*sin(0.3*tk), 0.9*cos(0.3*tk), 0.15];

    % Shift formation offsets so the newly elected leader takes the apex
    shifted_offsets = offsets - offsets(leader_id, :);

    u_form = formation_controller(pos, vel, shifted_offsets, adj_curr, v_leader_pos, v_leader_vel);
    u_rep  = apf_avoidance(pos, 1.2, 2.5);
    acc    = u_form + u_rep;

    for i = 1:N_uav
        if active_mask(i)
            vel(i, :) = vel(i, :) + dt * acc(i, :);
            pos(i, :) = pos(i, :) + dt * vel(i, :);
            pos_hist(i, :, k) = pos(i, :);
        end
    end
end

figure('Name', 'Fault-Tolerant Swarm Formation', 'Color', 'w');
hold on; grid on; view(35, 25);
colors = lines(N_uav);
for i = 1:N_uav
    p_i = squeeze(pos_hist(i, :, :))';
    plot3(p_i(:,1), p_i(:,2), p_i(:,3), 'Color', colors(i,:), 'LineWidth', 1.6, ...
          'DisplayName', sprintf('UAV %d', i));
end
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Fault-Tolerant Swarm Reconfiguration after Leader Loss (t = 6s)');
legend('Location', 'best');
