# Quadruped Robot (Spot Micro Scale-Up) - Engineering and Control Documentation

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%2F%20Iron-blue?logo=ros)](https://docs.ros.org/)
[![CAD](https://img.shields.io/badge/CAD-Onshape%20%7C%20SolidWorks-orange?logo=autodesk)](https://www.onshape.com/)
[![Firmware](https://img.shields.io/badge/Firmware-Arduino%20%7C%20micro--ROS-green?logo=arduino)](https://arduino.cc)
[![Video Demo](https://img.shields.io/badge/Video-1080p%20Assembly%20Demo-red?logo=youtube)](media/assembly_video.mp4)
[![License](https://img.shields.io/badge/License-MIT-brightgreen.svg)](LICENSE)

This repository contains the complete mechanical CAD designs, assembly sequencing, firmware calibration routines, and algorithmic specifications for a quadruped robot platform. The project covers both the Onshape/SolidWorks Exploded CAD Assembly for the desktop prototype and a comprehensive system engineering roadmap for scaling up to a 10-14 kg dynamic quadruped robot.

---

## Visual Demonstration & Exploded Assembly Video

> **Interactive Video Demonstration:** Watch the complete 3D exploded view and assembly sequence animation below.

[![CAD Exploded View & Assembly Animation](images/assembly_preview.gif)](media/assembly_video.mp4)

* Click to download / stream the full 1080p 60FPS video: **[`media/assembly_video.mp4`](media/assembly_video.mp4)**
* Video Duration: **01:01** | Resolution: **1920x1080 Full HD** | Source: **Onshape CAD Explode Sequencing**

---

## Table of Contents

1. [Project Overview and Scale-Up Objectives](#1-project-overview-and-scale-up-objectives)
2. [Benchmarking Analysis](#2-benchmarking-analysis)
3. [System Architecture and Engineering Roadmap](#3-system-architecture-and-engineering-roadmap)
   - [A. Mechanical Hardware and Structure](#a-mechanical-hardware-and-structure)
   - [B. Actuators and Power Transmission](#b-actuators-and-power-transmission)
   - [C. Electronics and Embedded Controllers](#c-electronics-and-embedded-controllers)
   - [D. Software and Control Algorithms](#d-software-and-control-algorithms)
4. [Assembly, Bill of Materials and CAD Breakdown](#4-assembly-bill-of-materials-and-cad-breakdown)
   - [Assembly Video Breakdown](#assembly-video-breakdown)
   - [Exploded View CAD Sequencing](#exploded-view-cad-sequencing)
   - [Assembled CAD Model](#assembled-cad-model)
   - [Bill of Materials (BOM)](#bill-of-materials-bom)
   - [Pre-Assembly Calibration Protocol](#pre-assembly-calibration-protocol)
5. [Repository Structure](#5-repository-structure)
6. [Getting Started and Calibration Workflow](#6-getting-started-and-calibration-workflow)
7. [References and Links](#7-references-and-links)

---

## 1. Project Overview and Scale-Up Objectives

The primary objective is twofold:
1. **Desktop Scale Model Validation:** Verify 3D assembly mating, joint tolerances, cable routing, and kinematics using standard micro-actuators.
2. **Industrial Scale-Up Blueprint:** Define mechanical specifications, quasi-direct-drive (QDD) actuators, high-discharge power distribution, and real-time ROS 2 control architectures for a 10-14 kg autonomous platform capable of rough-terrain navigation and dynamic balance.

```mermaid
flowchart TD
    subgraph HighLevel [High-Level Controller - NVIDIA Jetson / Raspberry Pi 5]
        Gait[Bezier Gait Generation]
        IK[3-DoF Analytical Inverse Kinematics]
        Nav[Nav2 / SLAM Mapping]
        Bal[IMU Roll/Pitch Balance PID]
    end

    subgraph LowLevel [Low-Level Microcontroller - STM32 / ESP32]
        Interp[Joint Angle Interpolation @ 200-1000 Hz]
        CANComm[CAN-FD / PWM Command Generator]
    end

    subgraph Actuation [12-DoF Actuation Layer]
        FL[Front-Left Leg: 3 Joints]
        FR[Front-Right Leg: 3 Joints]
        RL[Rear-Left Leg: 3 Joints]
        RR[Rear-Right Leg: 3 Joints]
    end

    HighLevel -->|micro-ROS / Serial| LowLevel
    LowLevel -->|CAN-FD Bus| Actuation
```

### Target Scale-Up Specifications

| Metric | Desktop Prototype | Target Scaled-Up Model | Unitree Go1 (Reference) |
| :--- | :--- | :--- | :--- |
| Total Mass | 1.5 - 2.0 kg | 10.0 - 14.0 kg | 12.0 kg |
| Dimensions (L x W x H) | 280 x 160 x 180 mm | 550-700 x 320 x 350 mm | 645 x 280 x 400 mm |
| Payload Capacity | ~0.5 kg | 3.0 - 5.0 kg | ~3.0 - 5.0 kg |
| Degrees of Freedom (DoF) | 8 to 12 DoF | 12 DoF (3 DoF per leg) | 12 DoF (3 DoF per leg) |
| Actuator Technology | SG90 / MG90S Micro Servos | QDD BLDC + Planetary (6:1 / 8:1) | High-torque BLDC (6.33:1) |
| Peak Joint Torque | 0.25 N.m (2.5 kg.cm) | 35.0 - 60.0 N.m | 23.7 - 35.5 N.m |
| Chassis Construction | 3D Printed PLA / PETG | CNC 6061-T6 Aluminum + Carbon Fiber | Aluminum Alloy + Composite |
| Power Bus Voltage | 7.4V (2S LiPo) | 22.2V - 25.2V (6S LiPo, 60C) | 25.2V Battery Pack |
| Operating Time | 20 - 30 min | 45 - 60 min | ~45 - 60 min |

---

## 2. Benchmarking Analysis

To reliably support a dynamic payload in the 10-14 kg regime, structural rigidity and actuator power density must scale non-linearly:

```text
Torque Calculation for Knee Joint:
  Tau_knee = (Total_Mass * Gravity / 2) * Shin_Length * Dynamic_Factor
  
  For Mass = 14 kg, Shin_Length = 0.22 m, Dynamic_Factor = 1.5:
  Tau_knee = (14 * 9.81 / 2) * 0.22 * 1.5 = 22.7 N.m (Continuous) -> 45 to 60 N.m (Peak)
```

- **Actuator Selection:** Standard hobby servos lack backdrivability and thermal headroom. The scaled-up architecture transitions to Quasi-Direct Drive (QDD) brushless motors (e.g., AK60-6, RI80, or U8 planetary units) with low gear ratios to enable compliance and direct ground-reaction-force sensing via phase currents.
- **Thermal Management:** CNC aluminum chassis brackets double as heat sinks for the motor stators during prolonged dynamic trotting.
- **Structural Dynamics:** Carbon fiber tubes minimize leg inertia, maximizing swing-phase acceleration while maintaining high bending stiffness.

---

## 3. System Architecture and Engineering Roadmap

### A. Mechanical Hardware and Structure
- **Linkage Geometry:** Optimized 3-link kinematic chains per leg (Abduction/Adduction Hip Roll, Hip Pitch, Knee Pitch).
- **Materials:**
  - **Chassis Main Body:** CNC milled 6061-T6 aluminum skeleton with 2 mm carbon fiber upper and lower skid plates.
  - **Upper and Lower Leg Links:** 3K carbon-fiber tubes with press-fit aluminum joint hubs and dual sealed ball bearings (6802/6803-2RS) to eliminate axial play.
  - **Foot Pads:** High-durability TPU/Nitrile rubber hemispheres with embedded capacitive/FSR ground contact switches.

### B. Actuators and Power Transmission
- **Motive Actuation:** 12x QDD Brushless Outrunners with integrated magnetic absolute encoders (14-bit AS5047P / 16-bit AS5600) and FOC (Field-Oriented Control) driver boards.
- **Power Delivery Network (PDN):**
  - **Main Bus:** 6S LiPo (22.2V nominal, 5000-8000 mAh, 60C-100C discharge).
  - **Logic Regulation:** Dual synchronous buck converters (24V to 5V@5A for SBC; 24V to 12V@3A for auxiliary sensors/cameras).
  - **Protection:** Solid-state anti-spark switch, fuse block, and regenerative braking transient voltage suppressor (TVS diode clamp).

### C. Electronics and Embedded Controllers
- **High-Level Compute:** NVIDIA Jetson Orin Nano (40W) or Raspberry Pi 5 running Ubuntu 22.04 LTS + ROS 2 Humble. Responsible for trajectory generation, SLAM, depth vision, and state estimation.
- **Low-Level Microcontroller:** STM32H7 / STM32F4 or ESP32-S3 microcontroller communicating with the SBC over high-speed USB-CDC / UART (micro-ROS) and interfacing with actuators via dual isolated CAN Bus (CAN-FD @ 1-5 Mbps).
- **Inertial Measurement Unit (IMU):** 9-Axis BNO085 / ICM-20948 with on-chip sensor fusion filtering to output stable orientation quaternions at 400 Hz.

### D. Software and Control Algorithms

#### 1. Analytical 3-DoF Inverse Kinematics (IK)
Given a desired foot position (Px, Py, Pz) relative to the hip coordinate frame, joint angles (theta1, theta2, theta3) are computed analytically:

```text
theta1 = atan2(Py, -Pz) - atan2(sqrt(Py^2 + Pz^2 - d_hip^2), d_hip)

D = (Px^2 + Py^2 + Pz^2 - d_hip^2 - L1^2 - L2^2) / (2 * L1 * L2)

theta3 = atan2(-sqrt(1 - D^2), D)

theta2 = atan2(Px, sqrt(Py^2 + Pz^2 - d_hip^2)) - atan2(L2 * sin(theta3), L1 + L2 * cos(theta3))
```

#### 2. Gait Generation via Parametric Bezier Curves
Foot trajectories during the swing phase are generated using 12-point cubic Bezier curves to ensure continuous velocity and acceleration profiles, preventing ground impact shocks:

```text
B(t) = Sum_{i=0..n} [ C(n, i) * (1-t)^(n-i) * t^i * P_i ],  where t in [0, 1]
```

Supported gaits include **Static Crawl/Walk** (Duty factor = 0.75), **Trot** (Duty factor = 0.5, diagonal leg pairs), and **Dynamic Pace**.

#### 3. Closed-Loop Attitude and Balance PID
Body orientation error is corrected by dynamically adjusting the nominal foot contact points (x0, y0, z0) based on IMU roll and pitch feedback:

```text
Delta_Z_i = Kp * (Target_Angle - Current_IMU_Angle) + Kd * Angular_Velocity
```

---

## 4. Assembly, Bill of Materials and CAD Breakdown

### Assembly Video Breakdown

The demonstration video showcases the comprehensive 13-stage exploded view animation:

```text
Assembly Video Timeline:
[00:00 - 00:15] Stage 1-4: Lateral hip actuator seating and servo bracket alignment.
[00:15 - 00:35] Stage 5-8: Upper and lower leg linkages mounting with M3 fasteners.
[00:35 - 00:48] Stage 9-11: Central cable channel routing and internal chassis mating.
[00:48 - 01:01] Stage 12-13: Top protective cover installation and final assembled inspection.
```

- Direct Video File: [`media/assembly_video.mp4`](media/assembly_video.mp4)
- Animated Preview: [`images/assembly_preview.gif`](images/assembly_preview.gif)

---

### Exploded View CAD Sequencing
The mechanical assembly and exploded view step-sequencing were modeled in **Onshape** and exported to SolidWorks and STEP standards.

![Exploded View](images/exploded_view.png)

*The exploded view highlights the nested mounting of the lateral hip servos, inner chassis reinforcement, structural leg hubs, and fastener alignment.*

---

### Assembled CAD Model

![Assembled Quadruped Model](images/assembled_model.png)

---

### Bill of Materials (BOM)

| Item | Component Name | Qty | Format / Spec | File Path |
| :---: | :--- | :---: | :--- | :--- |
| 1 | Full CAD Assembly | 1 | STEP AP214 | [`cad/Assembly_1.step`](cad/Assembly_1.step) |
| 2 | Main Body Frame | 1 | SolidWorks Part (.SLDPRT) | [`cad/BodyV2.SLDPRT`](cad/BodyV2.SLDPRT) |
| 3 | Top Body Cover | 1 | SolidWorks Part (.SLDPRT) | [`cad/BodyCoverV2.SLDPRT`](cad/BodyCoverV2.SLDPRT) |
| 4 | Left Leg Linkage | 2 | SolidWorks Part (.SLDPRT) | [`cad/leftLeg.SLDPRT`](cad/leftLeg.SLDPRT) |
| 5 | Right Leg Linkage | 2 | SolidWorks Part (.SLDPRT) | [`cad/rightLeg.SLDPRT`](cad/rightLeg.SLDPRT) |
| 6 | SG90 Servo Actuators | 8-12 | SolidWorks Parts (.SLDPRT) | [`cad/SG90 - Micro Servo 9g - Tower Pro.1.SLDPRT`](cad/SG90%20-%20Micro%20Servo%209g%20-%20Tower%20Pro.1.SLDPRT) |
| 7 | Fasteners (M3 x 0.5 x 12) | 16+ | Socket Button Head (.SLDPRT) | [`cad/B18.3.4M - 3 x 0.5 x 12 SBHCS --C.SLDPRT`](cad/B18.3.4M%20-%203%20x%200.5%20x%2012%20SBHCS%20--C.SLDPRT) |

---

### Pre-Assembly Calibration Protocol

> **Zero Calibration Requirement:**
> Prior to assembling any servo horns, linkages, or leg segments to the motor splines, all actuators must be powered and centered to their **90-degree neutral position**. Mounting linkages without pre-calibration will cause mechanical clipping, joint limit saturation, and asymmetric gait kinematics.

Use the provided Arduino calibration sketch: [`scripts/servo_zero_calibration.ino`](scripts/servo_zero_calibration.ino).

```text
Calibration Workflow:
1. Connect Microcontroller (Arduino / ESP32) to PCA9685 driver (or direct GPIO).
2. Connect external 5V / 3A+ power supply (Ensure Common Ground).
3. Upload 'scripts/servo_zero_calibration.ino'.
4. Verify Serial Output confirms 90 degree center position on all channels.
5. Press-fit servo horns at EXACT 90 degree orthogonal angles.
6. Fasten M2 center horn screws and mount to chassis.
```

---

## 5. Repository Structure

```text
quadruped-robot-design-docs/
├── cad/
│   ├── Assembly_1.step                             # Full 3D Assembly CAD Exchange File
│   ├── BodyV2.SLDPRT                               # Main Chassis Base Structure
│   ├── BodyCoverV2.SLDPRT                          # Upper Protective Body Cover
│   ├── leftLeg.SLDPRT                              # Left Side Leg Linkage Structural Member
│   ├── rightLeg.SLDPRT                             # Right Side Leg Linkage Structural Member
│   ├── SG90 - Micro Servo 9g - Tower Pro.1.SLDPRT  # Micro Servo CAD Model Component 1
│   ├── SG90 - Micro Servo 9g - Tower Pro.2.SLDPRT  # Micro Servo CAD Model Component 2
│   ├── SG90 - Micro Servo 9g - Tower Pro.5.SLDPRT  # Micro Servo CAD Model Component 3
│   ├── SG90 - Micro Servo 9g - Tower Pro.6.SLDPRT  # Micro Servo CAD Model Component 4
│   └── B18.3.4M - 3 x 0.5 x 12 SBHCS --C.SLDPRT    # M3 Button Head Cap Screw Fastener
├── images/
│   ├── assembly_preview.gif                        # Animated Exploded & Assembly Demo
│   ├── exploded_view.png                           # Onshape Exploded View Interface Snapshot
│   └── assembled_model.png                         # Assembled CAD Model Rendering
├── media/
│   └── assembly_video.mp4                          # Complete Assembly and Explode Demonstration Video (1080p)
├── scripts/
│   └── servo_zero_calibration.ino                  # Dual-Mode (GPIO / PCA9685) Servo Zeroing Sketch
└── README.md                                       # Comprehensive Engineering Documentation
```

---

## 6. Getting Started and Calibration Workflow

### 1. 3D Model Inspection
- Import [`cad/Assembly_1.step`](cad/Assembly_1.step) into **Onshape**, **SolidWorks**, or **Fusion 360**.
- Verify mate constraints and joint range-of-motion limits (+/- 45 deg Hip Roll, -30 to +90 deg Hip Pitch, 0 to +120 deg Knee Pitch).

### 2. Servo Actuator Centering
1. Open [`scripts/servo_zero_calibration.ino`](scripts/servo_zero_calibration.ino) in the Arduino IDE.
2. Select your board (Arduino Uno, Nano, Mega, or ESP32).
3. If using a PCA9685 16-channel driver, set `#define USE_PCA9685 1`. Otherwise, connect signal pins to digital pins `2` through `9`.
4. Connect an external 5V / 3A DC power source to the servo power rails.
5. Upload the code and verify in the Serial Monitor (115200 baud) that all channels report zeroing at **90 degrees**.

### 3. Mechanical Assembly Sequence
1. Secure the four horizontal hip servos into the lower chassis mounting bays of [`BodyV2.SLDPRT`](cad/BodyV2.SLDPRT).
2. Attach the centered servo horns perpendicularly to the joint shafts.
3. Fasten the leg linkages ([`leftLeg.SLDPRT`](cad/leftLeg.SLDPRT) and [`rightLeg.SLDPRT`](cad/rightLeg.SLDPRT)) using M3 socket screws.
4. Route wiring through the internal central channel and mount the upper cover [`BodyCoverV2.SLDPRT`](cad/BodyCoverV2.SLDPRT).

---

## 7. References and Links

- **Spot Micro AI Community:** Open-source quadruped robotics design and kinematics framework.
- **Unitree Robotics:** Actuator power density and dynamic trotting benchmarks.
- **ROS 2 micro-ROS:** Real-time robotics middleware on microcontroller hardware.

---

*Authored and Maintained for Smart Methods Quadruped Robotics Development.*
