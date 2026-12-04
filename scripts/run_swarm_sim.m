%% Multi-UAV 3D V-Formation & Collision Avoidance Simulation
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

N_uav = 5;
dt = 0.02;
t  = 0:dt:15.0;
K  = numel(t);

% Desired V-formation offsets (m)
offsets = [
     0.0,  0.0, 0.0;
    -1.5,  1.5, 0.0;
    -1.5, -1.5, 0.0;
    -3.0,  3.0, 0.0;
    -3.0, -3.0, 0.0
];

% Undirected ring + leader-connected adjacency matrix
adj = ones(N_uav) - eye(N_uav);

% Initial scattered UAV positions and zero velocities
pos = [
    -1.0,  0.5, 0.5;
    -2.5,  2.5, 0.2;
    -2.0, -2.5, 0.8;
    -4.0,  4.0, 0.4;
    -4.5, -3.5, 0.6
];
vel = zeros(N_uav, 3);
pos_hist = zeros(N_uav, 3, K);

for k = 1:K
    tk = t(k);
    % Helical virtual leader trajectory
    leader_pos = [3.0*cos(0.3*tk), 3.0*sin(0.3*tk), 1.5 + 0.15*tk];
    leader_vel = [-0.9*sin(0.3*tk), 0.9*cos(0.3*tk), 0.15];

    u_form = formation_controller(pos, vel, offsets, adj, leader_pos, leader_vel);
    u_rep  = apf_avoidance(pos, 1.2, 2.5);
    acc    = u_form + u_rep;

    vel = vel + dt * acc;
    pos = pos + dt * vel;
    pos_hist(:, :, k) = pos;
end

% Plot 3D swarm trajectories
figure('Name', 'Multi-UAV Swarm Formation', 'Color', 'w');
hold on; grid on; view(35, 25);
colors = lines(N_uav);
for i = 1:N_uav
    p_i = squeeze(pos_hist(i, :, :))';
    plot3(p_i(:,1), p_i(:,2), p_i(:,3), 'Color', colors(i,:), 'LineWidth', 1.6, ...
          'DisplayName', sprintf('UAV %d', i));
    plot3(p_i(end,1), p_i(end,2), p_i(end,3), 'o', 'Color', colors(i,:), ...
          'MarkerFaceColor', colors(i,:), 'HandleVisibility', 'off');
end
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('5-UAV V-Formation 3D Trajectory Tracking');
legend('Location', 'best');
