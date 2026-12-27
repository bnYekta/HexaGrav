# Mathematical Model

All quantities in **HexaGrav** strictly use **SI units**: lengths in meters ($\text{m}$), masses in kilograms ($\text{kg}$), angles in radians ($\text{rad}$), time in seconds ($\text{s}$), forces in Newtons ($\text{N}$), torques in Newton-meters ($\text{N}\cdot\text{m}$), and electrical values in amperes ($\text{A}$) and volts ($\text{V}$).

---

## 1. Coordinate Frames & 3-DOF Forward Kinematics

For leg $i \in \{0,\dots,5\}$ mounted at body coordinates $\mathbf{p}_{m,i} = [x_{m,i},\, y_{m,i},\, z_{m,i}]^T$ with neutral azimuth $\psi_i$, the transformation from body frame to leg-local frame is:

$$
\begin{bmatrix} x_{\text{loc}} \\ y_{\text{loc}} \\ z_{\text{loc}} \end{bmatrix}
=
\begin{bmatrix}
\cos\psi_i & \sin\psi_i & 0 \\
-\sin\psi_i & \cos\psi_i & 0 \\
0 & 0 & 1
\end{bmatrix}
\left(\mathbf{p}_{\text{body}} - \mathbf{p}_{m,i}\right)
$$

Given joint vector $\mathbf{q} = [q_0,\, q_1,\, q_2]^T$ (coxa yaw, femur elevation, elbow-up relative tibia angle) and link lengths $(L_1, L_2, L_3)$:

$$
r(\mathbf{q}) = L_1 + L_2 \cos(q_1) + L_3 \cos(q_1 + q_2)
$$

$$
\mathbf{p}_{\text{loc}}(\mathbf{q}) =
\begin{bmatrix}
r(\mathbf{q}) \cos(q_0) \\
r(\mathbf{q}) \sin(q_0) \\
L_2 \sin(q_1) + L_3 \sin(q_1 + q_2)
\end{bmatrix}
$$

---

## 2. Closed-Form Analytical Inverse Kinematics

Given desired target $\mathbf{p}_{\text{loc}} = [x,\, y,\, z]^T$:

1. **Coxa Yaw**: $q_0 = \operatorname{atan2}(y, x)$ when $\sqrt{x^2 + y^2} > 10^{-5}\text{ m}$ (else $0$).
2. **Planar Triangle Distance**:
   $$l_f = \sqrt{x^2 + y^2} - L_1, \qquad d_{\text{raw}} = \sqrt{l_f^2 + z^2}$$
   To prevent triangle inequality breakdown and full-extension locking singularities, $d$ is clamped smoothly to $[|L_2 - L_3| + \varepsilon,\; L_2 + L_3 - \varepsilon]$, scaling $(l_f, z)$ radially onto the reachable sphere whenever `workspaceClamped = true`.
3. **Elbow-Up Knee & Femur Solutions** (with every $\arccos$ argument clamped to $[-1, 1]$):
   $$q_2 = \arccos\!\left(\operatorname{clamp}\!\left(\frac{L_2^2 + L_3^2 - d^2}{2 L_2 L_3},\,-1,\,1\right)\right) - \pi$$
   $$\beta_1 = \operatorname{atan2}(z_{\text{eff}},\, l_{\text{eff}}), \qquad \beta_2 = \arccos\!\left(\operatorname{clamp}\!\left(\frac{L_2^2 + d^2 - L_3^2}{2 L_2 d},\,-1,\,1\right)\right)$$
   $$q_1 = \beta_1 + \beta_2$$

---

## 3. Analytical 3x3 Jacobian & Manipulability

Differentiating $\mathbf{p}_{\text{loc}}(\mathbf{q})$ directly yields:

$$
\mathbf{J}(\mathbf{q}) =
\begin{bmatrix}
-r \sin q_0 & -\left(L_2 \sin q_1 + L_3 \sin(q_1 + q_2)\right)\cos q_0 & -L_3 \sin(q_1 + q_2)\cos q_0 \\
 r \cos q_0 & -\left(L_2 \sin q_1 + L_3 \sin(q_1 + q_2)\right)\sin q_0 & -L_3 \sin(q_1 + q_2)\sin q_0 \\
 0          & L_2 \cos q_1 + L_3 \cos(q_1 + q_2)                        & L_3 \cos(q_1 + q_2)
\end{bmatrix}
$$

The scalar manipulability / singularity metric matches $|\det(\mathbf{J})|$:

$$
\mu(\mathbf{q}) = \left| r(\mathbf{q}) \cdot L_2 L_3 \sin(q_2) \right|
$$

This metric naturally approaches zero at knee lock ($q_2 \to 0$) or when a foot collapses directly underneath the coxa yaw axis ($r \to 0$).

---

## 4. Quasi-Static Gravity Compensation Torque Model

World gravitational acceleration $\mathbf{g}_w = [0,\, 0,\, -g]^T$ (selected by `GravityPreset`: Earth $9.80665$, Moon $1.625$, Mars $3.72076$, Europa $1.315$, Ceres $0.28\text{ m/s}^2$) is rotated into body coordinates using body pitch $\theta_p$ and roll $\phi_r$:

$$
\mathbf{g}_{\text{body}} = g \begin{bmatrix} -\sin\theta_p \\ \cos\theta_p \sin\phi_r \\ -\cos\theta_p \cos\phi_r \end{bmatrix}
$$

Each leg experiences:
1. **Link Self-Weight**: $-\sum_{k=1}^{3} \mathbf{J}_{\text{com},k}^T (m_k \mathbf{g}_{\text{leg}})$, where link $k$ CoM is located at fraction $\lambda_k \in [0,1]$ along the link.
2. **Stance Weight Support**: For a leg carrying load fraction $\alpha_i$ ($\alpha_i = 1/N_{\text{stance}}$ when planted, $0$ during swing) of total chassis + payload mass $M_{\text{tot}}$:
   $$\boldsymbol{\tau}_i = \boldsymbol{\tau}_{\text{links}, i} + \mathbf{J}_{\text{foot},i}^T \left(\alpha_i M_{\text{tot}}\, \mathbf{g}_{\text{leg}}\right)$$

Steady-state compliance feedforward position offset for servo stiffness $k_p$ is bounded cleanly via:

$$
\Delta q_{\text{ff}} = \operatorname{clamp}\!\left(\frac{\tau_j}{k_p},\; -\Delta q_{\max},\; \Delta q_{\max}\right)
$$

---

## 5. C2 Minimum-Jerk Motion & Electromechanical Power Budget

- **Quintic trajectory phase easing**: $s(u) = 10u^3 - 15u^4 + 6u^5$, satisfying $s(0)=0,\, s(1)=1$ with $\dot{s}(0)=\dot{s}(1)=\ddot{s}(0)=\ddot{s}(1)=0$.
- **Soft swing arch**: $h(u) = \sin^2(\pi u)$, eliminating impact shock velocity at foot touchdown.
- **Per-joint electrical current estimate**:
  $$I_j = I_0 + \frac{|\tau_j| + \tau_{\text{fric}}}{k_t \, \eta_{\text{gear}}}$$
- **Loaded bus voltage sag & brownout margin**:
  $$V_{\text{bus}} = V_{\text{nom}} - R_{\text{int}} \sum_{j=0}^{17} I_j, \qquad V_{\text{margin}} = V_{\text{bus}} - V_{\text{cutoff}}$$
- **360-degree continuous-rotation closed loop**: wraps shortest-path error $\Delta\theta = \operatorname{wrap}_{\pi}(\theta_{\text{target}} - \theta_{\text{meas}})$, applies PID + torque feedforward with anti-windup integral clamping, skips neutral mechanical deadband `deadbandHalfUs`, and commands `stopPulseUs` immediately if external feedback is marked invalid.
