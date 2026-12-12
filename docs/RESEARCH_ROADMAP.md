# Research roadmap

Stages are planned sequentially; completed and planned work are distinguished.

## Stage 1 — Simulation and physical validation (in progress)
**Objective:** establish trustworthy model/contact behavior. **Method:** controlled drops, paddle impacts, reachability and collision checks. **Implementation:** repeatable scripts, parameter records, state logging. **Evaluation:** stable repeatable simulation and comparison to measurements where available. **Deliverables:** validated configuration and baseline dataset.

## Stage 2 — Classical Cartesian and differential IK (planned)
**Objective:** track Cartesian targets with bounded joint motion. **Method:** damped Jacobian pseudoinverse, joint-limit handling, Cartesian velocity control. **Implementation:** controller module and comparison to position IK. **Evaluation:** tracking error, smoothness, limit violations, latency. **Deliverables:** reusable controller and baseline report.

## Stage 3 — Ball prediction and impact planning (planned)
**Objective:** predict feasible contact state/time. **Method:** estimate position/velocity, predict trajectory, plan reachable impact pose/velocity. **Implementation:** prediction and planner modules. **Evaluation:** prediction error and interception success on defined initial conditions. **Deliverables:** planner and scenarios.

## Stage 4 — Stable repeated bouncing (planned)
**Objective:** regulate post-impact trajectory. **Method:** velocity-aware impact control and apex-height feedback. **Implementation:** contact detection, bounce controller, logging. **Evaluation:** consecutive contacts, height error, failure rate and repeatability, with thresholds defined before trials. **Deliverables:** reproducible classical-control results.

## Stage 5 — Gymnasium environment and SAC (planned)
**Objective:** formulate task for learning. **Method:** Gymnasium interface and SAC candidate. **Implementation:** reset/termination, bounded actions, reward ablations, training config. **Evaluation:** curves over seeds and held-out starts. **Deliverables:** environment and SAC baseline; neither exists in this checkout.

## Stage 6 — Robustness and algorithm comparison (planned)
**Objective:** assess sensitivity. **Method:** noise, observation delay, domain randomization; compare SAC/PPO and classical baseline. **Implementation:** perturbations and evaluation harness. **Evaluation:** success/regulation metrics nominally and under perturbation. **Deliverables:** comparison report and dataset.

## Stage 7 — ROS 2 integration (planned)
**Objective:** connect validated control to ROS 2. **Method:** driver/interface with explicit timing. **Implementation:** nodes, launch/config, safety limits, simulation interface first. **Evaluation:** timing, tracking, fault behavior; hardware if available. **Deliverables:** ROS 2 package and integration record.

## Stage 8 — Smart/compliant paddle (planned)
**Objective:** investigate impact sensing and compliance. **Method:** instrumented/compliant paddle and measured impact response. **Implementation:** mechanical/electrical design, sensing and calibration. **Evaluation:** repeatable measurements against simulation. **Deliverables:** prototype documentation and sim-to-real findings, subject to hardware access.
