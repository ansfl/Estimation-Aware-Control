&nbsp; &nbsp;  &nbsp;  &nbsp; &nbsp;  &nbsp;  &nbsp; &nbsp;  &nbsp;  &nbsp; &nbsp;  &nbsp;  &nbsp; &nbsp;  &nbsp;  &nbsp;  <img src="data/Logo.png" width="700" class='center'/>

# Estimation-Aware Control

### Introduction
Traditional control architectures rely heavily on the **Certainty Equivalence (CE)** principle, which cleanly separates state estimation from control design. While this decoupling works beautifully in ideal linear systems, it quickly breaks down during aggressive maneuvers and under severe disturbances. 

Our proposed Estimation-Aware framework abandons the "blind" CE assumption. By actively embedding estimation quality (uncertainty) directly into the feedback law, we structurally decouple and isolate estimation-induced feedback loops. Compared to the nominal baseline (brown), the EA framework (green) successfully mitigates severe cross-coupling and prevents catastrophic divergence under unmodeled disturbances.

<p align="center">
  <strong>▶️ Click the animation to launch the simulator</strong>
  <a href="https://ansfl.github.io/Estimation-Aware-Control/simulator/index.html">
    <img src="data/Quad_Chase_2.gif" width="825" alt="Quadrotor Chase Simulation" />
  </a>
  <br>
  <br>
</p>

---
### Intuition: Why Pure Prediction Fails

To understand why estimation-aware control is necessary, imagine a simple pendulum. We can fully describe its state using just two variables: **angular position** ($\theta$) and **angular rate** ($\dot{\theta}$). 

In an ideal deterministic setting, first-principles physics allows us to perfectly predict system dynamics, subject only to sampling limits:

<table align="center">
  <tr>
    <td align="center">
      <img src="data/SP_Pend_Linear.gif" width="400" alt="Deterministic Pendulum Animation" />
      <br />
      <sub><b>Ideal Pendulum Motion</b></sub>
    </td>
    <td align="center">
      <img src="data/SP_States-ezgif.gif" width="350" alt="Ideal Phase Portrait" />
      <br />
      <sub><b>Deterministic State Evolution</b></sub>
    </td>
  </tr>
</table>

In reality, however, a naive predictive model fails to accurately capture the true system behavior due to three inherent physical limitations:

1. **Non-Determinism:** Mathematical process models can only describe nominal behavior based on initial conditions. They ignore unpredictable internal dynamics and external environmental inputs (such as wind gusts or friction variations) that occur over time.
2. **Noisiness:** Real-world systems suffer from both process noise (unmodeled physical disturbances) and measurement noise (inherent sensor inaccuracies). Without feedback correction, these errors accumulate and compound over time.
3. **Undersampling & Discretization:** Physical microcontrollers operate on discrete time steps. Integrating continuous-time physics at discrete intervals introduces truncation errors, which can destabilize a purely predictive controller.

When these are taken into account, drift becomes inevitable, as the estimates fail to accurately capture the true system states:

<table align="center">
  <tr>
    <td align="center">
      <img src="data/SP_Pend_Stoch.gif" width="400" alt="Stochastic Pendulum Animation" />
      <br />
      <sub><b>Stochastic Pendulum Behavior</b></sub>
    </td>
    <td align="center">
      <img src="data/SP_States_Stoch.gif" width="350" alt="Stochastic Phase Portrait" />
      <br />
      <sub><b>Actual vs. Predicted State Drift</b></sub>
    </td>
  </tr>
</table>

---

### Does Standard Feedback Control Helps ?

This fundamental challenge persists even when we introduce standard feedback control to stabilize the system in an upright position. Model inaccuracies, combined with persistent external disturbances, significantly complicate the controller's task. In demanding scenarios, traditional feedback struggles, leading to highly degraded control performance or outright instability:

<p align="center">
  <img src="data/Pend_unstable.gif" width="700" class='center' alt="Unstable Pendulum Feedback Control" />
</p>

Achieving marginal stability under these conditions is notoriously difficult. It often demands restrictive workarounds, such as forcing higher sampling rates, increasing control loop bandwidth, or relying on fragile, ad-hoc manual weight tuning:

<p align="center">
  <img src="data/Pend_stable.gif" width="700" class='center' alt="Marginally Stable Heavily Tuned Feedback Control" />
</p>

---

### The Solution: Estimation-Aware Control
Rather than relying on manual tuning, our framework feeds real-time estimation uncertainty—quantified via covariance—directly back into the control loop. Agnostic to the underlying control design, this paradigm structurally regularizes control action to respect the estimator's "blindness" within the feasible state space.

Here, we apply this framework to an incremental nonlinear dynamic inversion (INDI) controller (1, blue), augmenting the step increment $\Delta\boldsymbol{u}_k$ (2, magenta) with an Estimation-Aware (EA) term (3, orange). This term maps the covariance matrix $\boldsymbol{\Sigma}_k$ into an uncertainty-gated operator (4, green) that dynamically attenuates or cross-projects state estimates $\dot{\hat{\boldsymbol{x}}}_k$ to guarantee closed-loop stability.

<p align="center">
  <img src="data/Fig_Ctrl_Law_new.png" width="650" class='center' alt="Estimation-Awareness EoM" />
</p>

By closing the loop on estimation quality, the controller modulates its aggressiveness—softening control effort during high uncertainty to prevent self-excitation, and sharpening response as confidence is restored. This yields lower overall control effort with reduced kinematic drift.

Below, a direct comparison in straight-and-level flight illustrates how the nominal baseline quickly drifts (left), whereas the EA-based controller maintains trajectory tracking:

<table align="center">
  <tr>
    <td align="center" style="background-color: white;">
      <img src="data/Quad_Level_Untuned.gif" width="380" alt="Nominal Coordinated Turn" />
      <br />
      <sub><b>Nominal</b></sub>
    </td>
    <td align="center" style="background-color: white;">
      <img src="data/Quad_Level_Tuned.gif" width="380" alt="EA Coordinated Turn" />
      <br />
      <sub><b>EA-based</b></sub>
    </td>
  </tr>
</table>

Similarly, during a coordinated turn, the baseline accumulates tracking errors from unmodeled disturbances, while the EA-based controller (right) consistently adheres to the circular reference path throughout the maneuver:

<table align="center">
  <tr>
    <td align="center" style="background-color: white;">
      <img src="data/Coord_Untuned.gif" width="380" alt="Nominal Coordinated Turn" />
      <br />
      <sub><b>Nominal</b></sub>
    </td>
    <td align="center" style="background-color: white;">
      <img src="data/Coord_Tuned_px.gif" width="380" alt="EA Coordinated Turn" />
      <br />
      <sub><b>EA-based</b></sub>
    </td>
  </tr>
</table>


## Code

The code can be implemented using MATLAB R2022b or any later releases, and is organized as follows :

### Directory tree
<pre>
[root directory]
├── code
|   ├── main.m
|   ├── S_Init.m
|   ├── S_Solve.m
|   ├── f_Runga_Kutta.m
    ...
|   ├── 
    └── u_saturation.m
├── data
...
└── requirements.txt
<!--  Readme.md -->
</pre>

File | Purpose
--- | --- 
**main** | Main Launcher file
**S_Solve** | Nonlinear incremental solver using state and control jacobians
**f_Runga_Kutta** | 4-th order numerical solver for **f(x_k,u_k)**
**System_Parameters** | Upload all relevant system parameters
**u_saturation** | Actuation physical limitations

---

## Estimation-Aware Simulator
Be sure to explore our interactive simulator, where you can adjust the estimation-awareness level to blend nominal INDI with full EA feedback (at zero, both vehicles share the same controller).

<p align="center">
  <a href="https://ansfl.github.io/Estimation-Aware-Control/simulator/index.html">
    <img src="data/EA_Race.png" width="700" class="center" alt="Estimation-Aware Race" />
  </a>
  <br>
  <strong>▶️ Click the Figure</strong>
</p>

## Citation

If you find this repository useful in your research, please consider citing our preprints:
```bibtex
@misc{engelsman2026revisiting,
  title  = {Revisiting Certainty Equivalence: The Structural Coupling Between Estimation and Control in Underactuated Nonlinear Systems},
  author = {Daniel Engelsman and Itzik Klein},
  year   = {2026},
  eprint = {2607.07276},
  url    = {https://arxiv.org/abs/2607.07276},
}

@misc{engelsman2026eacontrol,
  title  = {Estimation-Aware Control on Quadrotor State Manifolds via Anisotropic Covariance Filtering},
  author = {Daniel Engelsman and Itzik Klein},
  year   = {2026},
  eprint = {2611.15498},
  url    = {https://arxiv.org/abs/2611.15498},
}
