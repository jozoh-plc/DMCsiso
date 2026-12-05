# DMCsiso – Single-Instance SISO DMC Library for B&R Automation Studio 6

Model Predictive Control (MPC) library implementing the **Dynamic Matrix Control (DMC)** algorithm for **Single-Input, Single-Output (SISO)** systems in **B&R Automation Studio 6**.

It is compatible with old one Function block MTMpcSisoLite (AS4).

## Overview

* **Control Type:** SISO (1 manipulated variable, 1 controlled variable)
* **Architecture:** Single-instance (designed for standalone control loops)
* **QP solver**  Hildreth’s solution of quadratic programming
* **Target Platform:** B&R Automation Studio 6

## Installation

1. Click the green **Code** button above and select **Download ZIP**.
2. Extract the downloaded `DMCsiso-main.zip` archive and rename the inner folder from `DMCsiso-main` to **`DMCsiso`** (or re-zip it as `DMCsiso.zip`).
3. Open your project in **B&R Automation Studio 6**.
4. In the *Logical View*, right-click on **Libraries** and select **Import Library** (from folder or `.zip`).

## Related Libraries

* **[DMCsisoM](https://github.com)** – Multi-Instance SISO DMC library
* **[DMCmimoM](https://github.com)** – Multi-Instance MIMO DMC library
