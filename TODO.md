# TODO

- Keep topic documents (`docs/*.md`) synchronized with architecture, simulation,
  and Research Vault decisions.
- Add package-local `AGENTS.md` files only when a package has rules that are
  genuinely narrower than `src/fusionlynx/AGENTS.md`.
- Link hardware and Gazebo simulation experiment configurations/results from the
  Research Vault without copying raw bags, databases, or generated build output
  into this repository.
- Validate `fusionlynx_gazebo` multi-scene (`warehouse_lab`, `corridor_atrium`)
  Nav2 navigation and fusion profiles (`A`–`G`) alongside real-robot runs.
- **Adaptive Factor Lightweight Neural Network (`state_fusion_backend`)**:
  - Investigate integrating a lightweight neural covariance / adaptive-factor
    estimator (e.g., compact MLP / 1D-TCN / GRU deployed in C++ via ONNX Runtime
    or LibTorch, targeting `< 1 ms` CPU inference latency) that predicts
    time-varying measurement noise scales (`wheel_*_sigma`, `lio_*_sigma`) and
    slip/degradation weights from sliding-window wheel kinematics, IMU, and
    FAST-LIO residual/NIS features.
  - Preserve hard runtime safety invariants: strictly bounded positive-definite
    noise outputs (`[sigma_min, sigma_max]`), deterministic fallback to
    classical Huber / health gating on timeout or invalid outputs, and zero
    violation of `state_fusion_backend` lifecycle and TF contracts.
  - Calibrate production `state_fusion_backend.yaml` wheel vs. LIO base weights
    and run paired ablations (fixed sigmas vs. rule-based health gating vs.
    lightweight neural adaptive factors) across synthetic mecanum-slip
    simulations (`fusionlynx_gazebo`) and real-robot slip/degraded datasets.
