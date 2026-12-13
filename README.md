# Cart-Pole Discrete-Time LQR in ROS 2 (`pendulum_lqr`)

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![License](https://img.shields.io/badge/License-Apache--2.0-green)

A self-contained ROS 2 (Jazzy) simulation and discrete-time Linear Quadratic Regulator (DLQR) balancing controller for an inverted pendulum on a cart, complete with URDF modeling, live RViz2 3D visualization, interactive parameter tuning, and `rqt_plot` support.

![Cart-Pole LQR Demo](assets/cartpole_lqr.gif)

---

## Highlights

- **Nonlinear Plant Simulation**: Full nonlinear cart-pole dynamics integrated with 4th-order Runge-Kutta (RK4) at **200 Hz** with 5 substeps (1 ms integration step).
- **Exact Discrete-Time LQR**: Linearizes about the upright equilibrium ($\theta = 0$), discretizes with exact zero-order hold (`expm`), and solves the Discrete Algebraic Riccati Equation (`solve_discrete_are`) at **100 Hz** ($T_s = 10\text{ ms}$).
- **Live Interactive Control**: Reset the pendulum via a ROS 2 service, move the cart setpoint (`x_ref`), and retune LQR weights (`q_diag`, `r`, `max_force`) on the fly without restarting nodes.
- **Standalone & Ready to Run**: Pure Python (`rclpy`, `numpy`, `scipy`) with URDF, RViz2 config, launch file, and unit tests included.

---

## System Architecture

![ROS 2 System Architecture](assets/architecture.png)

### ROS 2 Interfaces

| Interface | Type | Direction / Rate | Description |
| :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | `plant` → `lqr_controller`, `robot_state_publisher` (200 Hz) | Cart & pole positions `[x, θ]`, velocities `[ẋ, θ̇]`, and applied cart force in `effort[0]` |
| `/cart_force` | `std_msgs/msg/Float64` | `lqr_controller` → `plant` (100 Hz) | Saturated horizontal force command $u \in [-F_{\max}, F_{\max}]$ (N) |
| `/reset_pendulum` | `std_srvs/srv/Trigger` | CLI → `plant` | Resets state to `[0, 0, initial_angle, 0]` and `force = 0` |
| `/robot_description` | `std_msgs/msg/String` | `robot_state_publisher` → `rviz2` | URDF XML (`urdf/cartpole.urdf`) |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | `robot_state_publisher` → `rviz2` | Link transforms (`world` → `cart` → `pole`) |

---

## Output Trajectories & Control Design

![Cart-Pole LQR Output Trajectories](assets/trajectory.png)

The state vector is $\mathbf{x} = [x,\ \dot{x},\ \theta,\ \dot{\theta}]^\top$, where $\theta = 0$ is upright and $\theta > 0$ tilts the pole tip toward $+x$.

With the default parameters ($M = 1.0\text{ kg}$, $m = 0.2\text{ kg}$, $l = 0.5\text{ m}$, $Q = \text{diag}(10, 1, 100, 1)$, $R = 0.1$, $T_s = 10\text{ ms}$), the discrete LQR gain is:

```text
K = [-9.14, -10.70, -68.77, -13.90]
```

The control law $u_k = \text{clip}\big(-K(\mathbf{x}_k - \mathbf{x}_{\text{ref}}),\ -F_{\max},\ F_{\max}\big)$ exhibits the classic non-minimum-phase response during setpoint steps (Plot B): the cart briefly nudges opposite to the target to lean the pole forward, then accelerates toward $x_{\text{ref}}$ and catches the pole upright.

---

## Quick Start

### Prerequisites

- **Ubuntu 24.04 + ROS 2 Jazzy** (other ROS 2 distros with `rclpy` + `rviz2` also work)
- System packages:
  ```bash
  sudo apt update && sudo apt install -y \
    python3-colcon-common-extensions \
    python3-numpy python3-scipy python3-pytest \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-rviz2 \
    ros-jazzy-rqt-plot
  ```

### Option A — Clone & Run Standalone (Fastest)

```bash
git clone https://github.com/ahmedyehia0906/Inverted-Pendulum-LQR-ROS.git pendulum_LQR_ROS
cd pendulum_LQR_ROS

source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash

# Launch simulation + controller + RViz2
ros2 launch pendulum_lqr pendulum.launch.py
```

### Option B — Inside an Existing ROS 2 Workspace

```bash
cd ~/ros2_ws/src
git clone https://github.com/ahmedyehia0906/Inverted-Pendulum-LQR-ROS.git pendulum_lqr

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pendulum_lqr
source install/setup.bash

ros2 launch pendulum_lqr pendulum.launch.py
```

### Headless Mode & Live Plotting

```bash
# Run without RViz2
ros2 launch pendulum_lqr pendulum.launch.py rviz:=false

# In a second terminal: live plot x, theta, and cart_force
source /opt/ros/jazzy/setup.bash
ros2 run rqt_plot rqt_plot /joint_states/position[0] /joint_states/position[1] /cart_force/data
```

---

## Interactive Experiments

While the launch file is running, open a second sourced terminal (`source /opt/ros/jazzy/setup.bash`) and try:

```bash
# 1. Reset the pendulum to initial_angle (default 0.1 rad) and watch it recover
ros2 service call /reset_pendulum std_srvs/srv/Trigger {}

# 2. Move the cart to a new setpoint while balancing the pole
ros2 param set /lqr_controller x_ref 0.8
ros2 param set /lqr_controller x_ref -0.5
ros2 param set /lqr_controller x_ref 0.0

# 3. Test a larger initial tilt angle
ros2 param set /plant initial_angle 0.35
ros2 service call /reset_pendulum std_srvs/srv/Trigger {}

# 4. Tune LQR weights live (recomputes K immediately via DARE)
ros2 param set /lqr_controller q_diag "[50.0, 2.0, 150.0, 2.0]"
ros2 param set /lqr_controller r 0.05
```

---

## Parameters (`config/params.yaml`)

| Node | Parameter | Default | Description |
| :--- | :--- | :--- | :--- |
| `/**` (shared) | `cart_mass` | `1.0` | Cart mass $M$ (kg) |
| `/**` (shared) | `pole_mass` | `0.2` | Point mass $m$ at pole tip (kg) |
| `/**` (shared) | `pole_length` | `0.5` | Pole length $l$ (m, matches URDF) |
| `plant` | `initial_angle` | `0.1` | Initial tilt $\theta_0$ from upright (rad) |
| `plant` | `sim_rate_hz` | `200.0` | Plant publish & tick rate (Hz) |
| `plant` | `substeps` | `5` | RK4 integration substeps per tick |
| `lqr_controller` | `control_rate_hz` | `100.0` | Controller update & DLQR sample rate (Hz) |
| `lqr_controller` | `q_diag` | `[10.0, 1.0, 100.0, 1.0]` | LQR state weights on `[x, ẋ, θ, θ̇]` |
| `lqr_controller` | `r` | `0.1` | LQR control effort weight $R$ |
| `lqr_controller` | `max_force` | `20.0` | Actuator force saturation limit (N) |
| `lqr_controller` | `x_ref` | `0.0` | Cart target position setpoint (m) |

---

## Project Structure

```text
pendulum_LQR_ROS/
├── assets/
│   ├── architecture.png        # ROS 2 system block diagram
│   ├── cartpole_lqr.gif        # Animated balancing & tracking demo
│   └── trajectory.png          # Tilt recovery & setpoint step plots
├── config/
│   └── params.yaml             # Physical & LQR controller parameters
├── launch/
│   └── pendulum.launch.py      # Launches plant, controller, RSP, and RViz2
├── pendulum_lqr/
│   ├── __init__.py
│   ├── dynamics.py             # Nonlinear ODE, RK4, ZOH, and DLQR solver
│   ├── plant_node.py           # 200 Hz simulated cart-pole ROS 2 node
│   └── lqr_controller_node.py  # 100 Hz DLQR controller ROS 2 node
├── resource/
│   └── pendulum_lqr            # ament package index marker
├── rviz/
│   └── pendulum.rviz           # Preconfigured RViz2 layout
├── test/
│   └── test_dynamics.py        # Physics, linearization, and DLQR unit tests
├── urdf/
│   └── cartpole.urdf           # Cart-pole URDF model
├── LICENSE                     # Apache-2.0
├── package.xml
├── setup.cfg
└── setup.py
```

---

## Running Tests

```bash
# Pure Python unit tests (dynamics, linearization, Schur stability, nonlinear tracking)
pytest test/

# Or through colcon after building
colcon test && colcon test-result --verbose
```

---

## License

Licensed under the [Apache-2.0 License](LICENSE).
