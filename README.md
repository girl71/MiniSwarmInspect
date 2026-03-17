# MiniSwarmInspect

A simulation-based prototype of a decentralized multi-robot swarm for autonomous inspection tasks, developed as a personal research project to explore the core challenges addressed in swarm robotics research — specifically coordination, local decision-making, and scalable inspection behavior on resource-constrained platforms.

> **Note:** This project is currently implemented in Webots simulation. The architecture is intentionally designed to mirror real embedded hardware constraints (ESP32 + FreeRTOS), with a clear migration path to physical deployment.

---

## Motivation

This project was built to practically explore the open research challenges described in recent swarm robotics literature:

- How can a group of resource-constrained robots coordinate **without centralized control**?
- How can **local sensing and communication** replace global information (e.g., GPS)?
- How does **decentralized role assignment** (leader/follower) emerge from local interactions?

These questions directly map to the core research challenges in distributed autonomous inspection systems.

---

## System Overview

Five e-puck robots operate in a shared environment containing walls, box obstacles, and a target inspection object (pipe). Each robot runs an **identical controller** with no prior knowledge of other robots' positions or roles — all coordination emerges from local sensing and peer-to-peer communication.

```
┌─────────────────────────────────────────────┐
│              Each Robot Runs:               │
│                                             │
│  Sensing → State Estimation → Decision      │
│     ↓              ↓              ↓         │
│  ps0–ps7       Odometry      Behavior FSM   │
│  (obstacle)  (encoder+GPS)  (4 states)      │
│                                             │
│         ← Peer Communication →              │
│        (Emitter / Receiver)                 │
└─────────────────────────────────────────────┘
```

---

## Architecture

### 1. State Estimation (Odometry)
Rather than relying on GPS throughout, the system uses **wheel encoder odometry** for position updates and **GPS-derived heading** as a heading reference — analogous to using wheel encoders + IMU yaw on a physical ESP32 platform.

- Position updated every timestep from encoder deltas
- GPS used only for initial position seeding
- Designed to be replaced by MPU-6050 IMU on real hardware

### 2. Decentralized Communication
Each robot **broadcasts** its position, distance to target, and current state every timestep using Webots Emitter/Receiver with binary-packed messages (`struct.pack("fffB")`).

- No central coordinator or shared memory
- Each robot processes only its **nearest neighbor's** data
- Binary protocol mirrors ESP-NOW frame structure on ESP32

### 3. Emergent Leader-Follower Coordination
Role assignment is fully decentralized:

- The robot **closest to the pipe** automatically becomes leader
- All other robots enter follower mode and maintain formation behind the leader
- Roles re-assign dynamically as relative distances change

This implements a simplified version of stigmergic coordination — a core concept in swarm intelligence.

### 4. Inspection Behavior (Orbit Controller)
The leader executes a **tangential orbit** around the inspection target:

- Radial error correction keeps the robot on the orbit radius
- Angle error drives differential wheel speed
- An **accumulated angle counter** tracks full orbits — the robot exits after `MAX_ORBITS` complete circles

### 5. Obstacle Avoidance
Reactive avoidance using the 8 infrared proximity sensors (`ps0`–`ps7`):

- Front, left, and right sensor zones
- Differential speed response proportional to sensor readings
- Random reorientation to escape L-shaped corner traps

---

## Finite State Machine

```
         ┌─────────────────────────────────┐
         │                                 │
    ┌────▼─────┐   near pipe + leader  ┌───┴────┐
    │  WANDER  ├──────────────────────►│  ORBIT │
    └────▲──┬──┘                       └───┬────┘
         │  │                              │
not      │  │ not leader             orbits done
leader   │  │                              │
resolves │  ▼                         ┌───▼────┐
         │ FOLLOW ◄──────────────────►│  DONE  │
         │                 leader     └────────┘
         └─────────────────────────────────────┘
```

---

## Hardware Migration Path

The simulation architecture maps directly to embedded hardware:

| Webots (Simulation) | ESP32 (Hardware) |
|---------------------|------------------|
| Wheel encoder sensors | Quadrature encoder interrupts |
| GPS heading estimation | MPU-6050 IMU (yaw) |
| Emitter/Receiver binary | ESP-NOW broadcast frames |
| Python main loop | FreeRTOS tasks (sensor / decision / comm) |
| Proximity sensors ps0–ps7 | VL53L0X ToF sensors |
| Single-threaded controller | Multi-threaded embedded firmware |

Planned next steps toward physical deployment:
- [ ] Port controller logic to C++ (ESP-IDF)
- [ ] Integrate MPU-6050 for IMU-based heading
- [ ] Implement ESP-NOW peer discovery and broadcast
- [ ] Add FreeRTOS task separation (sensing, decision, communication)
- [ ] Validate odometry drift on physical platform

---

## Configuration

| Parameter | Default | Description |
|-----------|---------|-------------|
| `ORBIT_RADIUS` | 0.23 m | Orbit distance from pipe center |
| `MAX_ORBITS` | 2 | Full circles before leaving pipe |
| `BASE_SPEED` | 5.5 rad/s | Normal drive speed |
| `OBSTACLE_THRESH` | 100 | IR sensor detection threshold |
| `FOLLOW_DISTANCE` | 0.25 m | Follower offset behind leader |
| `WHEEL_RADIUS` | 0.0205 m | e-puck wheel radius |
| `WHEEL_BASE` | 0.052 m | e-puck axle width |

---

## Requirements

- [Webots](https://cyberbotics.com/) R2023a or later
- Python 3.x (bundled with Webots)
- e-puck robot model with: `gps`, `ps0`–`ps7`, `left/right wheel motor`, `left/right wheel sensor`, `emitter`, `receiver`

---

## Relevance to Swarm Robotics Research

This project directly prototypes several open challenges in distributed robotic systems:

- **Decentralized coordination** without global state or central planner
- **Resource-constrained sensing** — odometry replaces GPS; local IR replaces maps
- **Scalable role assignment** — leader election based purely on local measurements
- **Inspection-oriented behavior** — structured orbit with completion tracking
- **Communication overhead management** — single nearest-neighbor message per timestep

These align with the core research objectives in scalable hardware and embedded intelligence for distributed autonomous inspection systems.

---

## Repository Structure

```
MiniSwarmInspect/
├── controllers/
│   └── swarm_controller/
│       └── swarm_controller.py    ← main robot controller
├── worlds/                        ← Webots world file
├── docs/
│   └── architecture.png
└── README.md
```

---

## Future Work:
- Integrate lightweight ML models for local anomaly detection on sensor data
- Explore probabilistic decision-making under uncertainty
