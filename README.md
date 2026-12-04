# Multi-UAV Swarm Formation & Collision Avoidance

A modular **MATLAB** simulation framework for decentralized multi-UAV formation control, consensus tracking, and artificial potential field (APF) collision avoidance.

## Features

- **Consensus Formation Controller** (`src/formation_controller.m`) — Graph-based leader-follower velocity & position consensus with relative formation offsets
- **APF Collision Avoidance** (`src/apf_avoidance.m`) — Repulsive potential field to prevent inter-UAV collisions during formation reconfiguration
- **Multi-UAV Swarm Simulation** (`scripts/run_swarm_sim.m`) — Simulates a 5-UAV V-formation tracking a 3D helical trajectory

## Getting Started

```matlab
run('scripts/run_swarm_sim.m')
```

## Author

- **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam))

## License

MIT License — see [LICENSE](LICENSE).
