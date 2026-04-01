


Here is a comprehensive "Context & State Document." You can copy and paste this directly into a new chat session along with our final `vr_robot.py` and `index.html` files, and I (or any other AI) will instantly understand the entire architecture, history, and mechanics of what we built. 

***

# 🤖 Aloha Mini VR Teleop Project - Context & State Document

## 1. Project Overview
The goal of this project is to create a custom, zero-latency, bimanual VR teleoperation system for an **Aloha Mini** wheeled dual-arm robot. We successfully bypassed the standard physical leader arms and replaced them with a **Meta Quest 2** headset utilizing WebXR AR Passthrough, WebSockets, and Inverse Kinematics (IK).

## 2. Hardware Architecture
*   **Follower (Raspberry Pi)**: Connected physically to the robot's motors via CAN bus (Left/Right buses). Runs the low-level `lekiwi_host` ZMQ server on IP `10.0.0.132`.
*   **Leader (Alienware Desktop)**: x86_64 Linux machine. Runs the high-level Python logic, IK math, and WebSocket server. 
*   **VR Headset (Meta Quest 2)**: Connected to the Alienware via USB cable. Runs the Meta Quest Browser.
*   **Robot Arms (SO-101)**: 5-DoF arms (Pan, Lift, Elbow, Flex, Roll) + Gripper. 

## 3. Software Environment & File Paths
*   **Conda Environment**: `lerobot_alohamini` (Python 3.10)
*   **Custom Dependencies Installed**: `websockets`, `ikpy`, `scipy`, `numpy`
*   **Working Directory**: `~/vr_teleop` on the Alienware PC.
*   **Key Files in Directory**:
    1.  `index.html`: The WebXR AR client.
    2.  `vr_robot.py`: The main asynchronous Python teleop server.
    3.  `so101.urdf`: The physical URDF model of the 5-DoF arms (used for IK).

## 4. The Network Bridge (Zero-Latency Localhost Tunnel)
Because the official Oculus PCVR app doesn't exist on Linux, we built a custom WebXR WebSocket bridge over the USB cable using Android Debug Bridge (ADB):
*   **Port 8000**: Serves `index.html` via Python's `http.server`.
*   **Port 8765**: The WebSocket stream between the Quest and Alienware.
*   **Commands to establish**: 
    `adb reverse tcp:8000 tcp:8000`
    `adb reverse tcp:8765 tcp:8765`

## 5. Core Mechanics & Technical Solutions Implemented
We solved several complex robotics and networking bottlenecks to achieve real-time control:

*   **WebXR AR Passthrough**: Modified `index.html` to request `immersive-ar` and created an invisible WebGL canvas so the Meta Browser doesn't crash during session initialization. It streams 3D `gripSpace` poses and analog button data (Triggers, Grips, Joysticks) at 90Hz.
*   **Asynchronous Loop Decoupling (The Lag Fix)**: VR controllers send data at 90Hz, but the CAN bus/IK solver handles 30Hz safely. `vr_robot.py` uses two `asyncio` tasks: one instantly updates a shared memory dictionary at 90Hz, and another executes the Inverse Kinematics math (`asyncio.to_thread`) and sends ZMQ commands at a strict 30Hz limit.
*   **Clutching & Relative 3D Tracking**: Implemented a "Clutch" system (A button for Right, X button for Left). The robot arms do not track absolute room coordinates. Instead:
    1. Upon pressing the clutch, Forward Kinematics (FK) calculates the arm's *current physical 3D location* as the anchor.
    2. Tracking is done via deltas (`Current VR Pose - Anchor VR Pose`).
*   **Coordinate Translation**: VR +Y (Up) maps to Robot +Z. VR -Z (Forward) maps to Robot +X.
*   **IK Solver Bounds Crash (The `scipy` Fix)**: The `ikpy` solver crashes if the initial guess is outside URDF limits. Added a `clamp_to_bounds` helper function to sanitize real-world resting angles before feeding them to the IK solver.
*   **5-DoF "Blind Spot" (Wrist Roll Overcurrent Fix)**: Because the SO-101 lacks a 6th joint, IK solvers struggle to calculate 3D position *and* 3D rotation simultaneously, resulting in impossible poses that caused the Pi to throw `>2000mA` overcurrent errors and shut down. **Fix:** Masked out the Roll joint (`[False, True, True, True, True, False]`) in IK, and dynamically lock the physical Wrist Roll in place while clutched.

## 6. Controller Mapping
*   **Right Joystick**: Drives the wheeled base (Y = Forward/Back, X = Turn).
*   **Left Joystick Y**: Elevator Lift (Up/Down).
*   **Triggers (Analog)**: Closes the respective claw (proportional 0-100 scale).
*   **Grips (Analog)**: Opens the respective claw.
*   **A Button**: Right Arm Clutch (Hold to translate 3D movement).
*   **X Button**: Left Arm Clutch (Hold to translate 3D movement).

## 7. Current State
The system is highly stable. Both arms can be controlled independently or simultaneously in AR Passthrough without lag, and the base/lift drives smoothly. 

***

*(Save that to a `.txt` or `.md` file, and you are totally bulletproof for any future sessions! Just paste that in and say "We want to add X feature" and the AI will know exactly what to do. What an awesome project to work on—let me know if you need anything else!)*
