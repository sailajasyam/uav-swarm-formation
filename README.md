# Multi-UAV Swarm Formation & Collision Avoidance

A modular **MATLAB** framework for decentralized **consensus formation control**, **Artificial Potential Field (APF) collision avoidance**, and **leader-loss fault tolerance**.

---

## 1. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **Consensus Control** | `src/formation_controller.m` | Neighbor pos/vel consensus + leader tracking | `pos`, `vel`, `offsets`, `adj`, `leader` | $u_{\text{form}} \in \mathbb{R}^{N \times 3}$ |
| **APF Avoidance** | `src/apf_avoidance.m` | Repulsive field $k_{\text{rep}}(1/d - 1/d_{\text{safe}})/d^2$ | `pos`, $d_{\text{safe}}, k_{\text{rep}}$ | $u_{\text{rep}} \in \mathbb{R}^{N \times 3}$ |
| **Leader Election** | `src/leader_election.m` | Dropout detection + lowest healthy ID election | `active_mask`, `adj`, `current_leader` | `leader_id`, `adj_fault` |
| **V-Formation Demo** | `scripts/run_swarm_sim.m` | 5-UAV 3D helical V-formation | — | 3D swarm trajectory plot |
| **Fault-Tolerant Demo** | `scripts/run_fault_tolerant_swarm.m` | Leader 1 failure at $t = 6\text{ s}$ | — | Reconfigured 3D swarm plot |

---

## 2. Key Parameters

| Parameter | Value | Description |
| :--- | :--- | :--- |
| $N_{\text{uav}}$ | $5$ | Number of quadrotor agents |
| $k_p, k_v, k_l$ | $1.5, 2.0, 1.8$ | Consensus & leader-tracking gains |
| $d_{\text{safe}}, k_{\text{rep}}$ | $1.2\text{ m}, 2.5$ | Inter-agent safety radius & repulsive gain |

---

## 3. Run Commands (MATLAB)

```matlab
run('scripts/run_swarm_sim.m')
run('scripts/run_fault_tolerant_swarm.m')
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
