# Piecewise Constant Curvature (PCC) model — 1 segment

This package uses PCC in **two related ways**:

1. **IMU → shape** (`lib/pcc_centerline.py`) — reconstruct the backbone curve from the tip orientation.
2. **κ → motors** (`lib/pcc_kinematics.py`) — map commanded curvatures to three tendon / encoder targets.

Both assume a **single continuum segment** of fixed arc length \(L\).

---

## 1. Geometric idea

A PCC segment bends with **constant curvature** \(\kappa\) (rad per unit length) in a plane whose orientation about the backbone is \(\phi\).

Bend angle over the full length:

\[
\theta = \kappa\, L
\]

If \(\kappa = 0\), the segment is a straight line of length \(L\) along \(+z\).

### Centreline (arc-length parameter \(s \in [0, L]\))

For \(\kappa \neq 0\):

\[
\begin{aligned}
x(s) &= \frac{1 - \cos(\kappa s)}{\kappa}\,\cos\phi \\
y(s) &= \frac{1 - \cos(\kappa s)}{\kappa}\,\sin\phi \\
z(s) &= \frac{\sin(\kappa s)}{\kappa}
\end{aligned}
\]

For \(\kappa \approx 0\): \(x=0,\ y=0,\ z=s\).

Units in this repo: **\(L\) in millimetres**, **\(\kappa\) in rad/mm**, positions in **mm**.

---

## 2. IMU → PCC reconstruction (`pcc_centerline.py`)

### Inputs

- \(q_0\): tip quaternion while the robot is **straight** (calibration pose)
- \(q\): tip quaternion at the current time (absolute rotation vector from BNO085)
- \(L\): segment arc length [mm]
- \(N\): number of centreline sample points

### Steps

1. **Relative orientation**

\[
q_{\mathrm{rel}} = q_0^{-1} \otimes q
\]

This removes the absolute world heading so only the bend relative to the straight pose remains.

2. **Distal disk normal**  
   Rotate the backbone axis \([0,0,1]^\top\) by \(R(q_{\mathrm{rel}})\):

\[
n = R(q_{\mathrm{rel}})\,[0,0,1]^\top
\]

3. **Bend parameters**

\[
\begin{aligned}
\theta &= \arccos(n_z) \\
\phi &= \operatorname{atan2}(n_y, n_x) \\
\kappa &= \theta / L
\end{aligned}
\]

4. **Discretize** \(s = 0 \ldots L\) and evaluate \(x(s), y(s), z(s)\) as above.

### API

```python
from pcc_centerline import reconstruct_centerline, average_quaternions

q0 = average_quaternions(list_of_quats)          # straight calibration
out = reconstruct_centerline(q0, q, L_mm, N)     # dict with theta, phi, kappa, x, y, z
```

---

## 3. Curvature command → three tendons (`pcc_kinematics.py`)

For **control**, curvatures are often written as planar components \((\kappa_1, \kappa_2)\) instead of \((\kappa, \phi)\):

\[
\kappa = \sqrt{\kappa_1^2 + \kappa_2^2},\quad
\phi = \operatorname{atan2}(\kappa_2, \kappa_1)
\]

Three cables at angles \(\psi_i \in \{0^\circ, 120^\circ, 240^\circ\}\) and radial offset \(r\) change length approximately as:

\[
\Delta L_i = -\, r\, L\,(\kappa_1 \cos\psi_i + \kappa_2 \sin\psi_i)
\]

Motor **relative** encoder angle (radians) with pulley radius \(R\):

\[
\Delta\theta_{\mathrm{enc},i} = \Delta L_i / R
\]

Absolute motor target = **saved home encoders** + \(\Delta\theta_{\mathrm{enc}}\).

### API

```python
from pcc_kinematics import PCCParameters, rel_enc_from_kappa

params = PCCParameters(L_seg_mm=155.0)
rel = rel_enc_from_kappa(kappa1, kappa2, params)   # shape (3,)
abs_targets = home_encoders + rel
```

Default geometric constants in `PCCParameters` (cable offset, pulley radius, etc.) should be edited to match your hardware if needed.

---

## 4. How this package uses both

| Path | Role |
|------|------|
| `1_seg_demo.py` | Holds / nudges motors; **visualizes** IMU→PCC centreline |
| Keyboard κ in the demo | Uses **kinematics** to turn \((\kappa_1,\kappa_2)\) into encoder targets |
| OpenGL plot | Uses **centerline** reconstruction from the tip IMU |
| `control_motors.py` | Sends explicit absolute encoder trajectories; still logs IMU→PCC |

---

## 5. Assumptions and limits

- Constant curvature (no shear / elongation model).
- Fixed arc length \(L\) (inextensible backbone approximation).
- Tip IMU rigidly attached to the distal disk; \(q_0\) taken when straight.
- Magnetic absolute RV can jump near motors — calibrate the BNO085 and/or compare Game RV if needed.
- Tendon map ignores friction, stretch, and routing compliance unless you retune parameters.

---

## 6. Symbol cheat sheet

| Symbol | Meaning | Typical unit here |
|--------|---------|-------------------|
| \(L\) | Arc length | mm |
| \(s\) | Arc coordinate | mm |
| \(\theta\) | Total bend angle | rad |
| \(\phi\) | Bend-plane angle | rad |
| \(\kappa\) | Curvature | rad/mm |
| \(\kappa_1,\kappa_2\) | Curvature components | rad/mm (kinematics file historically uses mixed scaling — check `PCCParameters`) |
| \(q, q_0\) | Quaternions \(w,x,y,z\) | — |
