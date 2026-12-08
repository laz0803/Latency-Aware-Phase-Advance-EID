# Phase-Lead Equivalent-Input-Disturbance (EID) Controller for Wearable Tremor Suppression

> **Project Status:** Active Work-in-Progress (December 2026)  
> This repository currently contains the core C++ control-loop header and implementation files (`eid.h`, `eid.cpp`) developed for an ongoing wearable wrist exoskeleton research project. Hardware integration, full closed-loop bench testing, and simulation scripts are actively under development.

## Overview
Pathological hand tremors (such as Essential Tremor and Parkinsonian tremor, typically oscillating in the 4–12 Hz band) degrade fine motor control. Traditional feedback controllers on lightweight wearable actuators suffer from phase lag introduced by sensor filtering, mechanical compliance, and actuator response delays—which can destabilize high-frequency tremor attenuation.

This codebase implements a discrete-time **Phase-Lead Equivalent-Input-Disturbance (EID)** controller in C++ designed for embedded microcontroller execution (Arduino / ARM Cortex-M). By estimating lumped external disturbances (tremor torques and unmodeled dynamics) and applying phase-lead compensation within the disturbance observer loop, the controller predicts and cancels involuntary oscillations in real time without suppressing voluntary wrist motion.

## Repository Contents
* **`eid.h`** — Class declarations, state-observer matrices/gains, discrete filter structures, and real-time update interfaces for the phase-lead EID estimator and control law.
* **`eid.cpp`** — Discrete-time implementation of the state observer, low-pass/phase-lead disturbance filter, disturbance estimation update, and bounded control output calculation.

## Control Architecture Summary
1. **Plant & State Observer:** Models nominal wrist-exoskeleton joint dynamics to estimate internal system states from inertial measurement unit (IMU) / encoder feedback.
2. **Disturbance Estimation (EID):** Computes the equivalent disturbance input required at the control channel to reproduce the observed state discrepancy.
3. **Phase-Lead Compensation:** Applies a discrete phase-lead filter to the estimated disturbance signal to counteract sensing and actuation phase lag across the 4–12 Hz tremor frequency band.
4. **Composite Control Law:** Combines nominal state-feedback tracking with the phase-compensated disturbance rejection term to generate real-time actuator commands.

## Roadmap (In Progress)
- [x] Core discrete-time Phase-Lead EID algorithm (`eid.h`, `eid.cpp`)
- [ ] IMU sensor fusion and voluntary-vs.-tremor motion separation layer
- [ ] Closed-loop hardware-in-the-loop (HIL) validation on wrist exoskeleton prototype
- [ ] MATLAB/Python frequency-response and phase-margin simulation benchmarks

## Author
Lawrence Zhao — Independent Bioengineering & Robotics Research (2026–2027)
