# 2-DoF Robot Arm in Simulink and Simscape Multibody

This folder is the Simulink part of [2D-Robotic-Arm-Simulation](../README.md). The MATLAB script version is in [`../src`](../src).

A planar two-link robot arm that follows a circle in a vertical plane, built as ready-to-open Simulink models for **MATLAB R2025a**. It comes in two versions with the same controller:

- **`robot_kol_2dof.slx`**: plain Simulink. The arm dynamics are written from the Lagrange equations with Fcn blocks. No Simscape needed.
- **`simscape_cad/robot_kol_2dof_cad.slx`**: Simscape Multibody with 3D CAD parts (base, two motors, two links, payload). Mechanics Explorer shows the arm moving.

<p align="center">
  <img src="media/arm_cad_3d.gif" width="48%" alt="CAD arm drawing the circle"/>
  <img src="media/cad_onizleme.png" width="48%" alt="CAD parts"/>
</p>
<p align="center">
  <img src="media/arm_2d_modes.gif" width="90%" alt="Mode 1 vs mode 2 tracking"/>
</p>

<sub>The animations are drawn in Python from the simulation log of the model (`dogrulama/anim.py`), using the same STL parts the Simscape model loads.</sub>

## What it does

- The tip draws a circle (center (0.45, 0.25) m, radius 0.15 m, 4 s per lap) with gravity acting along −y.
- A **0.2 kg payload** sits at the tip, and the controller does not know about it, so the controller works with an imperfect model, as on a real arm.
- Reference trajectory → inverse kinematics → controller → ±25 N·m motor limit → arm → forward kinematics.
- Two controllers, selected with `kontrol_modu` in the model's InitFcn:
  1. **Computed torque + PID** (ωn = 10 rad/s, Kp = 300, Kd = 30, Ki = 1000)
  2. **PD + gravity compensation** for comparison

## Results (after the first lap, t > 4 s)

| Controller | Max joint error | Max tip error |
|---|---|---|
| Computed torque + PID | 0.45° | 3.1 mm |
| PD + gravity compensation | 0.65° | 10.9 mm |

The Simscape Multibody version gives the same results as the Fcn-block version (largest difference in the logged torques ≈ 1e-5 N·m), because both use the same masses, lengths and inertias.

## How to run

1. Download the repository (Code > Download ZIP) and set MATLAB R2025a's current folder to `simulink/`.
2. Plain Simulink version: `open_system('robot_kol_2dof.slx')` and press **Run**.
3. CAD version (needs Simscape and Simscape Multibody): `cd simscape_cad`, `open_system('robot_kol_2dof_cad.slx')`, **Run**. Keep the six `.stl` files next to the `.slx`.

All parameters live inside the models: *Modeling > Model Settings > Model Properties > Callbacks > InitFcn*. When the simulation ends, a results figure opens automatically.

## Arm parameters

| | Link 1 | Link 2 |
|---|---|---|
| Length | 0.5 m | 0.4 m |
| Mass | 1.0 kg | 0.8 kg (+0.2 kg payload) |
| Joint damping | 0.1 N·m·s/rad | 0.1 N·m·s/rad |

## Repository layout

| Path | Contents |
|---|---|
| `robot_kol_2dof.slx` | Simulink model with Lagrange dynamics in Fcn blocks |
| `simscape_cad/` | Simscape Multibody model, STL parts it loads, STEP parts and a STEP assembly |
| `README_TR.md` | Full write-up in Turkish: step-by-step Lagrange derivation, Christoffel terms, a worked numeric example, inverse kinematics, controller design, results |
| `sonuc_mod1.png`, `sonuc_mod2.png` | Result plots for both controllers |
| `media/` | Animations, CAD preview, block diagram layouts |
| `dogrulama/` | Python scripts that generate the models and CAD parts and check them with an independent simulation |

## How the models were checked

The `.slx` files were generated with the Python scripts in `dogrulama/`, following the file format of models saved by R2025a. An independent checker (`dogrulama/slx_check.py`) reads every block and connection back from the `.slx`, verifies ports and wiring, and simulates the diagram. For the Multibody version it rebuilds M(q) and G(q) from the bodies, frames and joints in the file. Its results match a separate solution of the equations of motion (`dogrulama/sim_check.py`). Regenerating the `.slx` files requires R2025a example models as format templates, which are not included here.

The CAD parts were modeled with CadQuery (`dogrulama/cad_parts.py`). The STEP files can be opened and edited in SolidWorks, Fusion or Onshape. Export an edited part as STL under the same name and the model will use it.
