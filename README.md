# DMCsiso – Single-Instance SISO DMC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

It is compatible with old one Function block MTMpcSisoLite (AS4).

## Overview

* **MPC Algorithm Type:** Dynamic Matrix Control - DMC
* **Cost functon:**  $$J(\mathbf{x}) = Q \sum_{j=1}^{P} \left[ \hat{y}(k+j \mid k) - w(k+j) \right]^2 + R \sum_{i=0}^{M-1} \Delta u(k+i)^2$$
* **Control Type:** SISO (1 manipulated variable, 1 controlled variable)
* **Architecture:** Single-instance (designed for standalone control loops)
* **QP solver:**  Hildreth’s solution of quadratic programming
* **Target Platform:** B&R Automation Studio 6
* **Compatibility:** Based on the `MTMpcSisoLite` structure of the **Expert Controller Design** library, usable for projects converted to AS6.
*  **Programming language:** ANSI C

## Installation

1. Click the green **Code** button above and select **Download ZIP**.
2. Extract the downloaded `DMCsiso-main.zip` archive and rename the inner folder from `DMCsiso-main` to **`DMCsiso`** (or re-zip it as `DMCsiso.zip`).
3. Open your project in **B&R Automation Studio 6**.
4. In the *Logical View*, right-click on **Libraries** and select **Import Library** (from folder or `.zip`).

<p align="center">
  <img src="docs/import_library.png" alt="ADD lib to the folder Libraries in AS6" width="691"><br>
  <em>Adding the library - unzip and rename folder to DMCsiso.</em>
</p>

## Using the Library
Implementation in ANSI C.

### Adding the Library to a Project

The folder of the library `DMCsiso` is copied to the project (*Logical View*, node **Libraries**) or added via **Add Object / Import Existing Object**. In the source file of the ANSI C task, `#include <DMCsiso.h>` is added (unless the development environment inserts it automatically). 

The instance of the block and the arrays for the model and the reference trajectory are declared in the variable file (`.var`), for example:

```iecst
VAR
    mpc01 : MTMpcSisoLite;
    f0y : ARRAY[0..399] OF LREAL;            (* step response *)
    f0z : ARRAY[0..399] OF LREAL;            (* disturbance response (optional) *)
    SetTrajectory : ARRAY[0..199] OF LREAL;  (* reference over the horizon *)
    u : LREAL;
    y : LREAL;
    w : LREAL;
    planned_trajectory : BOOL;
    planned_trajectory_old : BOOL;
    traj_init : BOOL;
END_VAR
```

### Preparing the Process Model

The model is obtained by identifying the step response of the process (by a step on the input or by estimation from measurements) with the sampling period $T_s$ equal to the controller period. The following rules apply when building it:

* The first element `OutRespAct0[0]` corresponds to $s_0 = 0$ and the second one, $s_1$, is the effect of the control action in the next sample (convention Eq. ```c s_0=0,  s_n=s_(N-1)  "for" n≥N ```); if the process has a transport delay, the first several values are zero.
* After settling ($n \ge N_h \approx 200$) the values should be constant; if possible, fill the rest of the array with the last value.
* The response is expressed in units of the controlled variable per unit of the control action, in the same units as `ActValue`, `Out` and `SetValue`.
* If the impulse response is available, set `FIRModel = TRUE`.

For simulation purposes a first-order model is generated according to Eq.: ```c s_n=b (1+a+⋯+a^(n-1) )=b (1-a^n)/(1-a),  K_p=(lim)┬(n→∞) s_n=b/(1-a)``` .

```c
double a = 0.92563990, b = 0.07416763, s = 0.0;
for (i = 0; i < 400; i++) { f0y[i] = s; s = a * s + b; }   /* s0 = 0, s1 = b, ... */
```

### Specifying the Reference Trajectory

The application program builds the array `SetTrajectory` before calling the block. In accordance with Section 2.8 two modes are used, switched by the variable `planned_trajectory`. When the mode changes and at start-up the array is filled with the current value `w`, so that no stale values remain in it that would otherwise be "shifted" into the controller window:

```c
/* before calling the block (w is the current setpoint) */
if (!traj_init || planned_trajectory != planned_trajectory_old)
{
    for (i = 0; i < 200; i++) SetTrajectory[i] = w;
    traj_init = 1;
}
planned_trajectory_old = planned_trajectory;

if (!planned_trajectory)           /* immediate change: whole array = w */
{
    for (i = 0; i < 200; i++) SetTrajectory[i] = w;
}

/* ... call MTMpcSisoLite(&mpc01) ... */

if (planned_trajectory)            /* planned change: shift and write to the end of the array */
{
    for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
    SetTrajectory[199] = w;
}
```

The order is important: in the planned mode the array is shifted and refilled **after** the block call, as described by Eq. ```c "SetValue" [i](k)=w_cmd (k-1-(i_w-i)),  i=0,…,i_w ```. In the immediate mode the array is filled **before** the call. If `CycleFactor > 1` is used, the shift in the planned mode should be performed only in the cycles in which the controller was actually recomputed.

**Choice of the mode:**

* **Immediate change** is simple and has no latency: for the controller a change of the reference is a step at the current instant. For large steps and small rate limits it reaches the target fastest from the instant of the command.
* **Planned change** adds latency between the command and the controller input, but the controller uses it for a smoother rise and for reaching the target at the instant of the reference change, provided the horizons are sufficient. It is suitable for profiles known in advance (ramps, positioning, synchronization). Writing to an index $i_w < 199$ shortens the latency; $i_w$ is then chosen from the interval $[P - 1, 199]$.

**Immediate and Planned Change**

Fig. 1 compares the two modes of specifying the reference with the basic setting.

<p align="center">
  <img src="docs/planned_vs_immediate operations.png" alt="Setpoint step: immediate and planned change" width="604"><br>
  <em>Figure 1. Setpoint step: immediate and planned change of the reference (values in controller cycles).</em>
</p>


### Complete Calling Example

Appendix A contains a complete example of the task. The essential part of the program:

```c
void _INIT ProgramInit(void)
{
	mpc01.Enable = 1; 
	mpc01.Update = 1;

    for (i = 0; i < 400; i++) {
		f0y[i] = s; s = a * s + b; 
	}   /* s0 = 0, s1 = b, ... */

	mpc01.Parameter.OutRespAct0 = f0y; /* link system dynamics */
	mpc01.Parameter.DistRespAct0 = f0z; 
	
	mpc01.Parameter.CycleFactor = 1;         
	mpc01.Parameter.OutSamplesMerge = 1; 	

	mpc01.Parameter.PredictionHorizon = 30;
	mpc01.Parameter.ControlHorizon    = 5;
	mpc01.Parameter.OutMoveSuppression = 0.8;
	mpc01.Parameter.WeightError        = 0.5;
	mpc01.Parameter.OutMax = 32700.0;  
	mpc01.Parameter.OutMin = -32700.0;
	mpc01.Parameter.OutDeltaMax = 400.0; 
	mpc01.Parameter.OutDeltaMin = 400.0;

	mpc01.SetValue     = SetTrajectory;    /* array of references */
	mpc01.ActValue     = y;                /* measured variable */
	mpc01.OutReference = u;                /* actual control action from the previous cycle */
	MTMpcSisoLite(&mpc01);
	mpc01.Update = 0;
	u = mpc01.Out;
}
```

`Update` is set to `1` at start-up and cleared after the first call; when horizons, weights or limits are changed, it is set to `1` again for one cycle.

```c
void _CYCLIC ProgramCyclic(void)
{
	/* reference over the horizon */
	if (!traj_init || planned_trajectory != planned_trajectory_old)
	{
		for (i = 0; i < 200; i++) SetTrajectory[i] = w;
		traj_init = 1;
	}
	planned_trajectory_old = planned_trajectory;
	if (!planned_trajectory)
		for (i = 0; i < 200; i++) SetTrajectory[i] = w;
	
	/* planned change: shift and write to the end of the array */
	if (planned_trajectory)
	{
		for (i = 0; i < 199; i++) SetTrajectory[i] = SetTrajectory[i + 1];
		SetTrajectory[199] = w;
	}

   /* controller */
	mpc01.ActValue     = y;
	mpc01.OutReference = u;
	MTMpcSisoLite(&mpc01);
	u = mpc01.Out;

	/* simulated process */
	y = a * y + b * u;
}
```
```c
void _EXIT ProgramExit(void)
{
	mpc01.Enable = 0;
	MTMpcSisoLite(&mpc01);
}
```

**Result**
<p align="center">
  <img src="docs/AS6_trace.png" alt="Setpoint step: planned change" width="523"><br>
  <em>Figure 2. Setpoint step: planned change of the reference (values in controller cycles).</em>
</p>
Settings: P = 30, M = 5, R = 0,8, Q = 0,5, OutDeltaMax/Min = 400

## Diagnostics and Error Codes

### Status Codes

| StatusID (different from AS4) | Meaning | Block reaction |
| :--- | :--- | :--- |
| `0` | No error | Normal operation |
| `-1083179008` | Null pointer `SetValue` or `OutRespAct0` | `Error = 1`, `Active = 0`, `Out` is not changed |
| `-1083179007` | Singular Hessian – increase `OutMoveSuppression` | `Error = 1`, `Active = 0` |
| `-1083179006` | Invalid parameters (weights, control or rate limits) | `Error = 1`, `Active = 0` |

After the cause has been removed, the error is cleared at the next call (the block evaluates the error in every cycle). On an error, the control action is not computed; in such a case, the application program has to ensure a safe state of the drive.

## Limitations of the Implementation

* **Single instance.** The working arrays are `static`, so several instances (or calls from several tasks with different priorities) would influence each other. If more instances are needed, the matrices have to be moved into the `Internal` structure (requires modifying `Types.typ`).
* **Horizon & model sizes.** Control horizon $M \le 50$, prediction horizon $P \le 200$, model length of `400` samples, and history of `199` increments (the model has to settle within $\approx 200$ samples).
* **Unused parameters and outputs.** `OutSamplesMerge`, `ActMax`, `ActMin`, `ActSlackWeight`, `OutSlackWeight`, and outputs `Slack`, `ConditionNr` are not used. This may be added in the future.
* **Sampling period.** The sampling period of the model must correspond to the controller period; the block cannot check this automatically.
* **Matrix updates.** Ransk of matrices $\mathbf{H}$, $\mathbf{E}$, and $\mathbf{P}$ are updated only when `Update` is triggered. Changing the model at runtime without `Update` affects the free response, but not the internal controller gains.
* **Execution time at `Update`.** The precomputation of the matrices (up to $\approx 14 M^3$ operations) is a one-off computational load that may exceed the task cycle time for large $M$. Therefore, `Update` should not be triggered during time-critical cycles.

## Related Libraries

* **[DMCsisoM](https://github.com/jozoh-plc/DMCsisoM)** – Multi-Instance SISO DMC library
* **[DMCmimoM](https://github.com/jozoh-plc/DMCmimoM)** – Multi-Instance MIMO DMC library
