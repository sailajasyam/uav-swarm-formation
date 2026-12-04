function [leader_id, active_mask, adj_fault] = leader_election(active_mask, adj, current_leader)
% LEADER_ELECTION Handles UAV dropout & dynamic leader re-election.
%
% Inputs:
%   active_mask    - Nx1 logical vector of healthy/active UAVs
%   adj            - NxN nominal communication adjacency matrix
%   current_leader - index of current leader UAV
%
% Outputs:
%   leader_id      - active leader index (lowest healthy ID if current failed)
%   active_mask    - updated healthy mask
%   adj_fault      - NxN adjacency matrix with failed UAV links zeroed

    if active_mask(current_leader)
        leader_id = current_leader;
    else
        healthy_ids = find(active_mask);
        if isempty(healthy_ids)
            error('All UAVs failed; no leader available.');
        end
        leader_id = healthy_ids(1);
    end

    adj_fault = adj;
    failed_ids = find(~active_mask);
    adj_fault(failed_ids, :) = 0;
    adj_fault(:, failed_ids) = 0;
end
