🤖 CORE-X | XBOTIX 2025
Galactic Core Restoration Robot

A fully autonomous competition robot designed and built by Team CORE-X
XBOTIX 2025 – University Category
Restoring balance to the Galactic Core through sensing, computation, and intelligent control.

📸 Team CORE-X – XBOTIX 2025

<div align="center"> <img src="team_images_with_robot/image_1.jpeg" width="45%" alt="Team CORE-X with Robot"/> <img src="team_images_with_robot/image_2.jpeg" width="45%" alt="Team CORE-X Competition"/> </div> <br/> <div align="center"> <img src="team_images_with_robot/image_3.jpeg" width="25%" alt="Robot Arena Setup"/> <img src="team_images_with_robot/image_4.jpeg" width="45%" alt="Team CORE-X Event"/> </div>


🌌 Project Overview

XBOTIX 2025 is a university-level robotics competition organized by the
Faculty of Engineering, University of Ruhuna, based on the theme
“Galactic Core Restoration.”

When the Galactic Core—an advanced central AI—was corrupted, chaos spread across the universe.
A guardian robot named EMO transmitted a distress signal to Earth.
Team CORE-X answered the call by designing and building a robot capable of autonomously completing all five restoration tasks under strict constraints:
No external control
Onboard power only
Fully autonomous decision-making

This repository documents the mechanical design, system architecture, and task logic of our robot.


🎯 Key Capabilities

Fully autonomous operation (no wired or wireless control)
PID-based line following with junction detection
Real-time color recognition & binary state decoding
Wall-following navigation
Onboard computation & memory handling
Precision object manipulation and throwing
Battery voltage detection and polarity alignment
Custom 3D-printed robotic arm & mechanisms


🏆 Task Breakdown – XBOTIX 2025


🔹 Task 1 – The Stabilizer Trials

Navigated an unknown line-following path
PID control using a custom 10-IR sensor array
Detected junction types in real time
Collected red and blue cubes
Precisely placed cubes into stabilizer sockets using a 3D-printed robotic arm


🔹 Task 2 – Quantum Towers Protocol

Detected tower colors to determine binary states
Identified illuminated (measured) qubits
Actuated a physical push button to collapse the unmeasured quantum state
Stored the resulting 3-bit binary value in internal memory


🔹 Task 3 – Firewall of Harmony

Performed wall-following navigation
Collected five harmonic fragments
Identified fragment colors using color sensors
Counted green fragments
Converted the count into a binary value and stored it internally



🔹 Task 4 – Firewall Storage Protocol

Used binary values obtained from Task 2 and Task 3
Performed onboard matrix multiplication
Calculated quotient and remainder
Designed and implemented a custom throwing mechanism
Threw fragments accurately into the correct storage boxes (A–D)


🔹 Task 5 – The Last Energy Cell

Implemented a diode-based voltage detection circuit
Used a voltage divider to distinguish dead vs alive batteries
Identified the correct battery autonomously
Picked, oriented, and placed it correctly using the robotic arm



🧠 System Architecture
🔧 Controller

ESP-based microcontroller

👁 Sensors

Custom 10-IR sensor array
TCS230 & TCS3472 color sensors
VL53L0X ToF distance sensor
Encoders for closed-loop motor control

⚙ Actuators
N20 DC motors with encoders
Servo motors
Stepper motor


🛠 Mechanical Design (3D Printed Parts)

All mechanical components were custom-designed and 3D printed.

<img width="296" height="263" alt="image" src="https://github.com/user-attachments/assets/78843db9-59a7-4e2f-8c85-f201ababa28f" />


Robotic arm & throwing mechanism


Recommended Print Settings

Material: PLA / PETG / ABS / TPU
Layer Height: 0.2 mm
Infill: 25–40%
Supports: Enabled where required


🚀 Getting Started

Print all STL files using recommended settings
Assemble base, arm, grabber, and throwing mechanism
Install motors, sensors, and wiring
Upload firmware and calibrate sensors
Test each task module independently


📜 Competition Rules

Official competition rules are included in this repository:

📄 University Category XBOTIX Rule Book
University category Xbotix-Rule-Book (1).pdf


👥 Team CORE-X

Competition: XBOTIX 2025
Category: University
Institution: Faculty of Engineering, University of Ruhuna

## 🧑‍✈️ Team Leader

**Saviru Ferdinando**  
GitHub: [@Saviru1](https://github.com/Saviru1)

---

## 🤝 Team Members

**Kaveesha K** — [@Kaveesha2K2](https://github.com/Kaveesha2K2)  
**Nithur R** — [@Nithur8](https://github.com/Nithur8)  
**Sathmi Siththara** — [@SathmiSiththara](https://github.com/SathmiSiththara)  
**Tharushi Abeyrathne** — [@TharushiAbeyrathne](https://github.com/TharushiAbeyrathne)


🌟 Experience Gained

Autonomous robotics system design
Embedded systems & sensor integration
Control algorithms (PID)
Mechanical design & 3D printing
Onboard computation & decision-making
Team collaboration under competition constraints


📄 License
This project is licensed under the MIT License.

Copyright (c) 2025
FERDINANDO K.P.S. S.M.D.S. S.

<div align="center">
🤖 Team CORE-X

XBOTIX 2025 – University Category
Restoring the Galactic Core, one autonomous task at a time.

</div>
