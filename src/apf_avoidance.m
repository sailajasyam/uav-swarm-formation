function u_rep = apf_avoidance(pos, d_safe, k_rep)
% APF_AVOIDANCE Artificial Potential Field repulsive force between UAVs.
%
% Inputs:
%   pos    - Nx3 UAV positions
%   d_safe - safety distance threshold (m), default 1.2
%   k_rep  - repulsive gain, default 2.5
%
% Output:
%   u_rep  - Nx3 repulsive acceleration commands

    if nargin < 2 || isempty(d_safe), d_safe = 1.2; end
    if nargin < 3 || isempty(k_rep),  k_rep  = 2.5; end

    N = size(pos, 1);
    u_rep = zeros(N, 3);

    for i = 1:N
        for j = 1:N
            if i == j, continue; end
            diff_ij = pos(i, :) - pos(j, :);
            d = norm(diff_ij);
            if d > 1e-4 && d < d_safe
                mag = k_rep * (1/d - 1/d_safe) / (d^2);
                u_rep(i, :) = u_rep(i, :) + mag * (diff_ij / d);
            end
        end
    end
end
