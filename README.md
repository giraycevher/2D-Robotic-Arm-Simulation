# 2-DOF Planar Robot Arm Simulation

A MATLAB simulation of a 2-link planar robot arm. I derived the dynamics with Lagrange, planned smooth trajectories and controlled the arm with computed torque control. Everything is written from scratch in base MATLAB, without the Robotics Toolbox.

The repository has two parts:

- [`src/`](src): the MATLAB script simulation (waypoints, 5th-order and double S-curve trajectories, computed torque control).
- [`simulink/`](simulink): the same arm as ready-to-open **Simulink** and **Simscape Multibody** models for R2025a, with 3D CAD parts, computed torque + PID control and a 0.2 kg payload the controller doesn't know about.

<p align="center">
  <img src="Robot_Arm_Sm.gif" alt="2-DOF Robotic Arm Simulation" width="650"/>
</p>

## What it does

- Trajectory: the end effector goes through waypoints. Between them the joints follow a 5th-order polynomial or a double S-curve, so the acceleration is continuous.
- Inverse kinematics: analytical, elbow-up or elbow-down.
- Dynamics: inertia matrix M(q), Coriolis matrix C(q, q̇) and gravity vector G(q) from the Lagrange equations.
- Control: computed torque control.

## Equations

The equation of motion of the arm:

$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) = \tau$$

where $q = [q_1, q_2]^T$ are the joint angles and $\tau$ are the joint torques.

Computed torque control uses the model to cancel the nonlinear terms:

$$\tau = M(q)\left(\ddot{q}_d + K_d \dot{e} + K_p e\right) + C(q, \dot{q})\dot{q} + G(q)$$

with $e = q_d - q$. If we put this into the equation of motion, the M, C and G terms cancel and the error follows

$$\ddot{e} + K_d \dot{e} + K_p e = 0$$

which is a linear second-order system, so $K_p$ and $K_d$ can be chosen like a normal PD controller.

## Results

End-effector path:

<p align="center">
  <img src="Robot%20Animation.png" alt="End-Effector Trajectory" width="650"/>
</p>

Joint torques and joint angles over the 20 s motion:

<p align="center">
  <img src="Dynamics%20Analysis.png" alt="Joint Torques and Positions" width="750"/>
</p>

There is also a video: [`Robot_Arm_Sim.mp4`](Robot_Arm_Sim.mp4).

## Simulink and Simscape Multibody version

The [`simulink/`](simulink) folder has the arm as two Simulink models with the same controller:

- `simulink/robot_kol_2dof.slx`: plain Simulink, Lagrange dynamics in Fcn blocks, no Simscape needed.
- `simulink/simscape_cad/robot_kol_2dof_cad.slx`: Simscape Multibody with CAD parts (base, two motors, two links, payload). Mechanics Explorer shows the arm drawing a circle.

<p align="center">
  <img src="simulink/media/arm_cad_3d.gif" width="48%" alt="CAD arm drawing the circle"/>
  <img src="simulink/media/cad_onizleme.png" width="48%" alt="CAD parts"/>
</p>
<p align="center">
  <img src="simulink/media/arm_2d_modes.gif" width="90%" alt="Computed torque + PID vs PD + gravity compensation"/>
</p>

<sub>The animations are drawn in Python from the model's simulation log, using the same STL parts the Simscape model loads.</sub>

The tip follows a circle (center (0.45, 0.25) m, radius 0.15 m, 4 s per lap) under gravity. After the first lap:

| Controller | Max joint error | Max tip error |
|---|---|---|
| Computed torque + PID | 0.45° | 3.1 mm |
| PD + gravity compensation | 0.65° | 10.9 mm |

How to run it, the arm parameters and how the models were checked are in [`simulink/README.md`](simulink/README.md). The full step-by-step Lagrange derivation with a worked numeric example (in Turkish) is in [`simulink/README_TR.md`](simulink/README_TR.md). The STEP files of the CAD parts are in `simulink/simscape_cad/`.

## Files

```text
src/
├── main.m                       # simulation loop, controller, animation
├── inverse_kinematics.m
├── Forward_kinematics.m
├── Padding.m                    # makes the segment lengths match for the S-curve
├── matrix/
│   ├── Mass.m                   # M(q)
│   ├── coriolis_matrix.m        # C(q, q_dot)
│   └── Gravity.m                # G(q)
└── Trajectory/
    ├── fifth_order_trajectory.m
    └── double_s_curve_traj.m

simulink/
├── robot_kol_2dof.slx           # Simulink model, Fcn-block dynamics
├── simscape_cad/                # Simscape Multibody model, STL and STEP parts
├── media/                       # animations, CAD preview, block diagram layouts
├── dogrulama/                   # Python scripts that build and check the models
├── README.md                    # how to run, parameters, results
└── README_TR.md                 # full derivation in Turkish
```

## How to run

Script version: only base MATLAB is needed. Open the folder in MATLAB and run `src/main.m`. You can change the waypoints (`workspace_traj`), link masses or `T_sim` at the top of `main.m`.

Simulink version: set the current folder to `simulink/` and open `robot_kol_2dof.slx`, or `simscape_cad/robot_kol_2dof_cad.slx` for the CAD model (needs Simscape and Simscape Multibody), then press **Run**.

## License

MIT
