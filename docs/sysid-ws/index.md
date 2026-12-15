# Go2 system identification

The SysId workspace pairs IIT DLS Lab's Go2 data collection tools with the ROS 2 Essentials Humble container. Run the offline MuJoCo calibration on Linux with a CPU, or use the separate Isaac Lab/PACE environment. The ROS container uses Ubuntu 22.04, Python 3.10 and CycloneDDS. [DLS identification pipeline](https://github.com/iit-DLSLab/sim2real-robot-identification)

## Upstream sources

The sources are checked in under `sysid_ws/vendor/`. Each import commit records the upstream branch and revision. ROS 2 Essentials adaptations are tracked as source edits in a separate commit.

| Component | Upstream branch | Imported revision |
| --- | --- | --- |
| [DLS identification pipeline](https://github.com/iit-DLSLab/sim2real-robot-identification/tree/253bf7ca53ca3519c20b58c27a8676a014441448) | `main` | `253bf7ca53ca3519c20b58c27a8676a014441448` |
| [PACE](https://github.com/leggedrobotics/pace-sim2real/tree/7ad0f45db5ed01103543ddc25a812fef61a998ab) | `main` | `7ad0f45db5ed01103543ddc25a812fef61a998ab` (v0.2.0) |
| [DLS Unitree HAL](https://github.com/iit-DLSLab/unitree-ros2-dls/tree/16794ce92901236a6625a10d798ccd52efd37b8a) | `main` | `16794ce92901236a6625a10d798ccd52efd37b8a` |
| [Unitree ROS 2](https://github.com/unitreerobotics/unitree_ros2/tree/66ae09858245ac3d2231c0cc209e36a88f8d7d03) | `master` | `66ae09858245ac3d2231c0cc209e36a88f8d7d03` (v0.3.0) |

The Docker build uses the imported Go2 HAL, DLS interfaces and Unitree ROS 2 source. It builds against the installed Humble libraries, and the collector sources those same DLS messages. Isaac Sim, Isaac Lab, Cartographer, RTAB-Map and RealSense are disabled in Compose.

## Reproduce the offline MuJoCo fit

From `sysid_ws`, use [uv](https://docs.astral.sh/uv/getting-started/installation/) to install MuJoCo 3.13.0 with its SysID extras and PyTorch 2.11 CPU in a host virtual environment. These commands use the bundled, trusted DLS `.pt` files.

```sh
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python \
    'mujoco[sysid]==3.13.0' 'torch==2.11.0+cpu' \
    --extra-index-url https://download.pytorch.org/whl/cpu \
    --index-strategy unsafe-best-match

export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
identification=vendor/sim2real-robot-identification
.venv/bin/python "$identification/sysid_mujoco/my_fit.py" \
    --robot go2 \
    --dataset "$identification"/datasets/go2/excitation_*.pt \
              "$identification/datasets/go2/trajectory_1.pt" \
    --output-dir runs/go2-all-five
```

This estimates per-joint damping, armature and friction loss from four independent excitations and one chirp. The fit saves `report.html`, `parameters.yaml`, and `nominal.xml` and `fitted.xml` for fixed-base replay. The XML exports reference model assets in the checkout. Keep the checkout with the results and record the revision, options and dataset paths for each fit.

### Evaluate a held-out recording

Fit the excitation recordings and reserve the chirp for replay. The following commands work in Bash.

```bash
identification=vendor/sim2real-robot-identification
.venv/bin/python "$identification/sysid_mujoco/my_fit.py" \
    --robot go2 \
    --dataset "$identification"/datasets/go2/excitation_*.pt \
    --output-dir runs/go2-four-fit

for model in nominal fitted; do
    .venv/bin/python "$identification/sysid_mujoco/eval_fit.py" \
        --robot go2 \
        --dataset "$identification/datasets/go2/trajectory_1.pt" \
        --model "runs/go2-four-fit/${model}.xml" \
        --output-dir "runs/go2-chirp-${model}" --no-show
done
```

Compare the per-joint and mean position errors in `metrics.json` and inspect `joint_trajectories.png`. The chirp is excluded from the four-recording optimization. DLS ships an already identified starting model, so use new recordings and a known starting model when measuring generalization. Use the same PD gains across the fit and validation recordings. The model embeds the recorded gain configuration.

In the reference run with MuJoCo 3.13.0, the all-five fit converged in seven iterations. The four-recording fit slightly increased the mean joint-position RMSE on the held-out chirp, from 0.005736 to 0.005983 radians.

After the actuator-only fit, repeat the fit with `--identify-link-mass`, then `--identify-center-of-mass`, then `--identify-inertia-tensor`, as warranted by holdout performance. Use `--inertial-bodies` to constrain the fit to the links your trajectories excite. Review bound hits and parameter plausibility on each run.

## Kitless Isaac Lab and PACE

Use the upstream Pixi lockfile in the identification checkout. This environment installs the kitless Isaac Lab 3.0.0 package, uses Python 3.12 and runs the Newton/MJWarp backend. Keep the Isaac Sim module disabled for this workflow. Run the example on a CUDA-capable host in a fresh shell and keep Warp's kernel cache in the workspace.

```sh
mkdir -p runs/warp-cache
export WARP_CACHE_PATH="$(realpath runs/warp-cache)"
cd vendor/sim2real-robot-identification
pixi install --locked -e isaaclab
pixi run --locked -e isaaclab python sysid_isaaclab/my_fit.py \
    --dataset datasets/go2/excitation_*.pt datasets/go2/trajectory_1.pt \
    --visualizer none physics=newton_mjwarp
```

For a short check of the pipeline add `--num_envs 80 env.sim2real.cmaes.max_iteration=1`. This ran one CMA-ES iteration over all five recordings on an NVIDIA RTX PRO 6000.

Inspect the upstream results before copying parameters. At the pinned revision `robot_model/go2/isaaclab_identified_parameters.py` assigns `bias` twice, leaving a scalar in place of the per-joint values. Prefer freshly fitted output with explicit joint names and parameter types. [Published Go2 parameter file](https://github.com/iit-DLSLab/sim2real-robot-identification/blob/253bf7ca53ca3519c20b58c27a8676a014441448/robot_model/go2/isaaclab_identified_parameters.py)

## Collect data from a physical Go2

### Build and check the Ethernet link

From `sysid_ws`, build locally and start a shell. Compose defaults to loopback on ROS domain 37. The hardware commands select the named Ethernet adapter on ROS domain 0.

```sh
export USER_UID=$(id -u)
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml up -d --no-build --pull never
docker compose -f docker/compose.yaml exec sysid-ws bash
```

Connect the Go2 Ethernet cable to the dedicated host adapter and set the adapter to `192.168.123.99/24` using the host's network settings. Check the adapter name with `ip -br -4 addr`. In the container, replace `enp3s0` with that adapter name. The probe subscribes to `/lowstate` and exits after the first message or a 15-second timeout. [Unitree ROS 2 network setup](https://github.com/unitreerobotics/unitree_ros2/blob/66ae09858245ac3d2231c0cc209e36a88f8d7d03/README.md)

```sh
./scripts/go2.sh probe enp3s0
```

### Record and excite

Secure the Go2 on a fixed-base test stand with its feet clear of the floor and enough space for the full joint sweep. Confirm the lab's stop procedure works and keep the stop operator at the stand. Stop other control nodes and review the configured gains and the Go2 model's `sys_id_1` and `sys_id_2` keyframes. HAL startup requests release of the robot's motion mode. The collector can command its initial posture as soon as it receives joint state.

Open three container shells. In the first, start recording to a fresh run directory. Use the same directory for the collector in the third shell.

```sh
./scripts/go2.sh record enp3s0 runs/go2-session-01
```

Run the HAL in the second shell, then start the collector in the third once the HAL has started. Both commands prompt for operator confirmation.

```sh
# Second shell
./scripts/go2.sh hal enp3s0

# Third shell
./scripts/go2.sh collect enp3s0 runs/go2-session-01
```

At the collector prompt, enter `startCollection`, select `trajectory`, then choose `chirp` or `excitation`. Use a conservative speed scale for the first run. Review the previewed joint ranges and peak velocities before confirming. For independent excitation, log the seed and use a different seed for validation. Wait for the collector to print the saved dataset path. Then stop the collector, stop the HAL, and stop the recorder to finalize the bag. Inspect it with `ros2 bag info runs/go2-session-01/bag` after sourcing Humble.

Keep the bag, the collector's files under `runs/go2-session-01/datasets/go2/`, the stand setup, the robot firmware version and the chosen trajectory settings together. The bag preserves recorder timestamps plus serialized Unitree and DLS messages. These include low-level state and commands, lidar timing when available, measured and desired joint positions and velocities, per-command gains, and the DLS state and command header timestamps. The collector's `.pt` format still uses a synthetic 200 Hz time grid, zero desired velocity and nominal gains. Use the bag for timing, per-sample gain schedules and drop analysis. The DLS state header follows the HAL's lidar clock estimate when available, while the command header uses the host ROS clock. Treat their clock domains separately.

A HAL command or state timeout clears the last setpoints and sends Unitree stop sentinels with zero gains. Keep the physical stopping procedure available throughout the test.

### Calibrate and transfer

Pass explicit paths to the new `.pt` recordings to the offline fit. Reserve a separate run for evaluation. The current MuJoCo fit assumes constant gains within each recording and shared gains across a fit. Keep the raw bag if future fits need to account for time jitter or changing gains.

Map the fitted values by joint and link name into the locomotion training model. Check units, joint order, actuator semantics and inertial reference frames. Preserve the training model's floating base and collision geometry and recheck closed-loop locomotion before deployment. The fixed-base data cannot fully identify floating-base or contact dynamics. [ROS 2 Essentials Go2 simulation](../go2-ws/index.md)

To bring up another robot, reuse the offline workflow with its model and recordings. Supply its own ROS interfaces, joint ordering, motion limits and trajectory configuration for hardware collection.

## Test the HAL without a robot

From the repository root, use the built SysId image and run the HAL against synthetic ROS messages in a network-isolated container.

```sh
docker compose -f sysid_ws/docker/compose.yaml -f - run --rm --no-deps --pull never -T \
    sysid-ws bash -c 'source /opt/ros/humble/setup.bash &&
        source /home/user/sysid-hal/install/local_setup.bash &&
        python3 /home/ros2-essentials/tests/workspace_smoke/workspaces/sysid_ws/go2_hal_loopback.py' <<'YAML'
services:
  sysid-ws:
    network_mode: none
YAML
```
