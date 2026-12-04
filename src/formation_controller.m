function u_form = formation_controller(pos, vel, offsets, adj, leader_pos, leader_vel, kp, kv, kl)
% FORMATION_CONTROLLER Consensus-based multi-UAV formation control law.
%
% Inputs:
%   pos        - Nx3 positions of N UAVs
%   vel        - Nx3 velocities of N UAVs
%   offsets    - Nx3 desired formation offsets relative to leader
%   adj        - NxN adjacency matrix of communication graph
%   leader_pos - 1x3 virtual leader position
%   leader_vel - 1x3 virtual leader velocity
%   kp, kv, kl - consensus & leader-tracking gains
%
% Output:
%   u_form     - Nx3 desired acceleration commands

    if nargin < 7, kp = 1.5; end
    if nargin < 8, kv = 2.0; end
    if nargin < 9, kl = 1.8; end

    N = size(pos, 1);
    u_form = zeros(N, 3);

    for i = 1:N
        % Neighbor consensus term
        cons = zeros(1, 3);
        for j = 1:N
            if adj(i, j) > 0
                err_p = (pos(j,:) - offsets(j,:)) - (pos(i,:) - offsets(i,:));
                err_v = vel(j,:) - vel(i,:);
                cons = cons + adj(i, j) * (kp * err_p + kv * err_v);
            end
        end

        % Leader-tracking term
        lead_p = (leader_pos + offsets(i,:)) - pos(i,:);
        lead_v = leader_vel - vel(i,:);

        u_form(i, :) = cons + kl * (lead_p + 0.8 * lead_v);
    end
end
