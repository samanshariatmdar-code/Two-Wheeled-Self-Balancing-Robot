# Two-Wheeled-Self-Balancing-Robot
End-to-end design, dynamic modeling, simulation, hardware fabrication, and closed-loop control of a **two-wheeled self-balancing robot**, developed as the course project for **Mechatronics** at the **University of Tehran** (Fall/Winter 2024–2025, Phase I &amp; II).
---

## Key Highlights & System Architecture

### 1. Dynamic Modeling, Control & Simulation (MATLAB / Simulink / Simscape)
- Derived the nonlinear equations of motion using the **Euler–Lagrange** formulation and linearized around the upright equilibrium to obtain the plant transfer function.
- Built a cascaded/dual-loop control architecture in **Simulink** (angle and motor angular velocity control) and modeled the physical multibody dynamics in **Simscape Multibody** with contact forces and joint actuation.
- Performed system identification using sinusoidal excitation and least-squares estimation in MATLAB, and added a closed-loop control subsystem in Simscape.

### 2. Mechanical Design & Motion Analysis (SolidWorks)
- Designed a two-tier acrylic chassis with geared DC motors, L-brackets, standoffs, battery pack, motor driver, and IMU placement considering center of mass (CoM), inertia, and sensor noise distance.
- Ran **SolidWorks Motion** analysis with gravity, static/kinetic contact friction, and motor speed inputs to evaluate stability and straight-line motion.

### 3. Electronics, Firmware & Android App
- **Core Hardware:** Arduino Uno R3, **MPU6050** IMU (accelerometer + gyroscope with DMP / Kalman filter concepts), **L298N** dual H-bridge motor driver, geared DC motors, LM2596 buck regulators, Li-ion battery pack, and Bluetooth module (HC-04 / HC-05).
- **Circuit & PCB:** Modeled circuits in Proteus and Fritzing, and created schematic/PCB footprints in **Altium Designer**.
- **Embedded Firmware (Arduino):** Implemented a 100 Hz (T = 0.01 s) **PID** balancing loop using MPU6050 DMP pitch angles, sensor offset calibration, and Bluetooth command handling (`su`, `sd`, `cw`, `ccw`).
- **Android Controller:** Built a Bluetooth remote-control app in **Android Studio (Java)** to send motion and rotation commands and test PID gains.

### 4. Fabrication & Experimental Testing (Phase II)
- Iterated on hardware during assembly—adding LM2596 voltage regulators, a rocker switch, a mini breadboard for cleaner wiring and mounting the MPU6050 properly, larger wheels, and updated standoff heights.
- Validated balancing and remote-controlled motion under **PID** tuning (`Kp = 40, Ki = 200, Kd = 1.75` in the Bluetooth test setup), tested payload stability with weights above **1.5 kg**, and demonstrated motion stability with an open cup of water on top.

---

## Tools & Technologies
- **Control & Simulation:** MATLAB, Simulink, Simscape Multibody
- **CAD & Motion:** SolidWorks, SolidWorks Motion
- **Embedded & Electronics:** Arduino (C/C++), MPU6050 IMU, L298N, Proteus, Fritzing, Altium Designer
- **Mobile App:** Android Studio, Java, Bluetooth SPP
