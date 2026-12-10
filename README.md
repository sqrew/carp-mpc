# `carp-mpc` — Sampling-Based Trajectory, Co-Design & $SO(3)$ Surface-Manifold `DIAL-MPC` / `iCEM` / `MPPI`

Standalone sampling-based Model Predictive Control library built on `carp-rl` and `carp-nn`, supporting product-space `[-1, 1]^M \times (S^1)^G \times \mathbb{R}^C` trajectory & co-design optimization, $SO(3)$ geodesic 3D SDF surface-manifold planning with Homotopy-Cluster Softmax, and composable Dawn/Tint-strict WebGPU (`WGSL`) parallel rollout generators.

## Modules

- **`mpc_spline.carp` (`MpcCandidate`, `MpcSpline`)**: $K$-knot $C^1$ smoothstep control splines, receding-horizon warm-start knot shifting, AR(1) temporally correlated exploration noise, and product-space perturbation across Euclidean motors, $(S^1)^G$ circular torus phases, and continuous co-design parameters.
- **`icem_dial.carp` (`DialBatchSummary`, `DialMpc`)**: Top-$E$ `iCEM` elite selection, slot-0 nominal System-1 policy baseline, uncorrupted Top-1 champion survivor, Fréchet circular mean on torus dimensions, online **DIAL-MPC elite-variance covariance annealing** (with TD-surprise $\sigma$-widening), and multi-batch/workgroup pooled reduction.
- **`manifold_mppi.carp` (`ManifoldPlan`, `ManifoldMppi`)**: $SO(3)$ geodesic parallel-transport rollout planner over arbitrary 3D SDF callbacks `(Fn [(Ref (Vector3 Double))] Double)` (walking `0 deg` floor $\to 90^\circ$ wall $\to 180^\circ$ inverted ceiling + Newtonian ballistic arcs) with **Homotopy-Cluster Softmax** (averaging strictly within basin radius $R_{\text{basin}}$ of the winning trajectory so symmetric obstacle flanks never average through solid rock) and commitment hysteresis.
- **`mpc_wgsl.carp` (`MpcWGSL`)**: Composable Dawn/Tint-strict WGSL parallel rollout and multi-WG reduction compute generators accepting pluggable WGSL user hooks `mpc_rollout_step`, `mpc_terminal_value`, and `mpc_world_sdf`.

## Running Tests

```bash
CARP_DIR=/home/sqrew/Desktop/Carp-fork /home/sqrew/.local/bin/carp -x --log-memory test/mpc_test.carp
```
