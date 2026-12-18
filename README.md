# 2-DOF Planar Robot Arm Simulation

A MATLAB simulation of a 2-link planar robot arm. I derived the dynamics with Lagrange, planned smooth trajectories and controlled the arm with computed torque control. Everything is written from scratch in base MATLAB, without the Robotics Toolbox.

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
```

## How to run

Only base MATLAB is needed. Open the folder in MATLAB and run `src/main.m`. You can change the waypoints (`workspace_traj`), link masses or `T_sim` at the top of `main.m`.

## License

MIT
