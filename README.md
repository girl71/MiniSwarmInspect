# 🤖 Webots Multi-Robot Controller

A Python controller for **Webots** simulation that drives multiple **e-puck** robots to navigate a field, avoid obstacles, and autonomously inspect a target pipe by orbiting around it a fixed number of times before resuming exploration.

---

## 📋 Features

### 🚧 Obstacle Avoidance
- Uses the e-puck's 8 built-in infrared proximity sensors (`ps0`–`ps7`)
- Detects walls and box obstacles in real time
- Steers away based on which side the obstacle is detected (front, left, or right)

### 🔍 Pipe Inspection (Orbit Mode)
- Detects when the robot is close to the target pipe using GPS distance
- Switches to **orbit mode** and circles the pipe at a defined radius
- Uses a **tangential movement algorithm**: the robot always faces perpendicular to the line between itself and the pipe, keeping a smooth circular path
- A **radial correction** term pulls the robot back onto the orbit radius if it drifts too close or too far

### 🔄 Orbit Counter
- Tracks the total angle swept around the pipe using GPS position
- Automatically counts full orbits (every 360°)
- After completing `MAX_ORBITS` full circles, switches to **done mode** and drives away
- Resets the orbit counter once the robot is far enough from the pipe, allowing re-inspection on the next visit

### 🌍 Multi-Robot Support
- A single controller file works for all robots in the scene (`e-puck`, `e-puck(1)`, ..., `e-puck(4)`)
- Each robot runs the controller independently with no inter-robot communication needed

### 🧭 Heading Estimation (No Compass Required)
- Estimates the robot's heading from consecutive GPS readings
- No compass device needed — works with the standard e-puck setup in Webots

---

## ⚙️ Configuration

All key parameters are at the top of the file for easy tuning:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `BASE_SPEED` | `5.5` | Normal movement speed (max 6.28 rad/s) |
| `TARGET_X` | `0.37` | X position of the pipe in the world |
| `TARGET_Y` | `0.0` | Y position of the pipe in the world |
| `ORBIT_RADIUS` | `0.23` | How far from the pipe center to orbit (meters) |
| `OBSTACLE_THRESH` | `100` | Sensor threshold for obstacle detection |
| `MAX_ORBITS` | `2` | Number of full circles before leaving the pipe |

---

## 🤖 Robot States

```
WANDER ──(near pipe)──► ORBIT ──(orbits done)──► DONE ──(far from pipe)──► WANDER
```

| State | Behavior |
|-------|----------|
| `WANDER` | Random forward movement + obstacle avoidance |
| `ORBIT` | Circles the pipe at `ORBIT_RADIUS` using tangential control |
| `DONE` | Drives away from the pipe after finishing orbits |

---

## 🛠️ Requirements

- [Webots](https://cyberbotics.com/) R2023a or later
- Python 3.x (bundled with Webots)
- e-puck robot model with:
  - GPS device (`gps`)
  - Proximity sensors (`ps0` – `ps7`)
  - Differential drive motors (`left wheel motor`, `right wheel motor`)

---

## 🚀 Usage

1. Open your Webots world containing e-puck robots and the target pipe
2. Assign `robot_controller.py` as the controller for each e-puck robot
3. Set `TARGET_X` and `TARGET_Y` to match your pipe's position in the world
4. Run the simulation

---

## 📁 File Structure

```
├── robot_controller.py   # Main controller (assign to all e-puck robots)
└── README.md
```
