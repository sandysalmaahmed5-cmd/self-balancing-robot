# Two-Wheel Self-Balancing Robot

**Course:** Automatic Control Systems (MEC214), May 2026
**Supervisor:** Dr. Muhammed Gaafar

Design, mathematical modelling, analog (Op-Amp) PID control circuit, simulation and embedded implementation of an inherently unstable two-wheel self-balancing robot (inverted-pendulum type system).

## Team
- Ahmed Mahmoud Ahmed Attia Hadhoud
- Salma Ahmed El-Sayed Hafez
- Malak Mohamed Hussein Abdel-Fattah
- Khadija Mohamed Youssef El-Sayed

## What's inside
- Equations of motion derived with the Euler-Lagrange method, linearised transfer function and state-space model (controllability / observability checks)
- PID controller tuned with root-locus and auto-tuning, with P / PI / PID comparison
- Analog control circuit built from cascaded Op-Amp stages
- Simulation in MATLAB / Simulink and a Simscape Multibody 3D model
- Arduino Uno firmware

## Repository structure
```
docs/       Full technical report (PDF) and presentation (PPTX)
simulink/   Simulink models (control system, simulation, Op-Amp circuit)
matlab/     MATLAB scripts (full analysis, Op-Amp PID step response)
firmware/   Arduino sketches
```

## MATLAB / Simulink
- `matlab/with_without_PID.m`: complete analysis (transfer function, stability, root locus, Bode, step response, PID design and comparison).
- `matlab/pre_opamp.m`: closed-loop step response with the Op-Amp PID gains.
- Open the `.slx` files in `simulink/` with Simulink.

## Arduino firmware
Hardware: Arduino Uno, MPU6050 (I2C, address 0x68), L298N motor driver, DC geared motors.

Two sketches are included:
- `firmware/SelfBalancingRobot/`: standalone sketch, no external libraries needed (reads the MPU6050 directly over Wire).
- `firmware/self_balancing_robot_FIXED/`: version based on the libraries `PID_v1`, `LMotorController`, `I2Cdev` and `MPU6050_6Axis_MotionApps20`. Install these libraries before compiling.

Tune the PID gains on the bench (hold the robot in your hand), starting with a low Ki and raising Kd to damp oscillation.

## Documentation
See `docs/Self_Balancing_Robot_Report.pdf` for the full report.
