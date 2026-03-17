from controller import Robot
import math
import random
import struct

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# --- Motors ---
leftMotor  = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

# --- Wheel encoders ---
left_enc  = robot.getDevice("left wheel sensor")
right_enc = robot.getDevice("right wheel sensor")
if left_enc:  left_enc.enable(timestep)
if right_enc: right_enc.enable(timestep)

# --- GPS (init + fallback) ---
gps = robot.getDevice("gps")
if gps: gps.enable(timestep)

# --- Proximity sensors ---
ps = []
for i in range(8):
    s = robot.getDevice(f'ps{i}')
    if s:
        s.enable(timestep)
    ps.append(s)

# --- Communication ---
emitter  = robot.getDevice("emitter")
receiver = robot.getDevice("receiver")
if receiver: receiver.enable(timestep)

# ==================== Settings ====================
TARGET_X        = 0.37
TARGET_Y        = 0.0
ORBIT_RADIUS    = 0.23
BASE_SPEED      = 5.5
OBSTACLE_THRESH = 100
MAX_ORBITS      = 2

WHEEL_RADIUS    = 0.0205
WHEEL_BASE      = 0.052
FOLLOW_DISTANCE = 0.25

STATE_WANDER = 'wander'
STATE_ORBIT  = 'orbit'
STATE_DONE   = 'done'
STATE_FOLLOW = 'follow'

# ==================== Odometry ====================
odom_x      = 0.0
odom_y      = 0.0
odom_angle  = 0.0
prev_left   = None
prev_right  = None
gps_initialized = False

# ==================== Robot state ====================
state           = STATE_WANDER
step_count      = 0
orbit_done      = False
last_angle      = None
total_angle_sum = 0.0
orbit_count     = 0

neighbor_x         = None
neighbor_y         = None
neighbor_dist_pipe = None
neighbor_state     = None

# ============================================================
def set_motors(left, right):
    MAX = 6.28
    leftMotor.setVelocity(max(-MAX, min(MAX, left)))
    rightMotor.setVelocity(max(-MAX, min(MAX, right)))

def get_ps():
    return [s.getValue() if s else 0 for s in ps]

# ============================================================
#  Odometry — heading from GPS movement, position from encoders
# ============================================================
prev_gps_x = None
prev_gps_y = None

def update_odometry():
    global odom_x, odom_y, odom_angle
    global prev_left, prev_right, gps_initialized
    global prev_gps_x, prev_gps_y

    # First step: init position from GPS
    if not gps_initialized and gps:
        pos = gps.getValues()
        odom_x, odom_y = pos[0], pos[1]
        prev_gps_x, prev_gps_y = odom_x, odom_y
        if left_enc and right_enc:
            prev_left  = left_enc.getValue()
            prev_right = right_enc.getValue()
        gps_initialized = True
        return odom_x, odom_y, odom_angle

    # Update heading from GPS movement (no IMU needed)
    if gps:
        pos = gps.getValues()
        gx, gy = pos[0], pos[1]
        if prev_gps_x is not None:
            dx = gx - prev_gps_x
            dy = gy - prev_gps_y
            if math.sqrt(dx*dx + dy*dy) > 2e-4:
                odom_angle = math.atan2(dy, dx)
        prev_gps_x, prev_gps_y = gx, gy

    # Update position from wheel encoders
    if left_enc and right_enc and prev_left is not None:
        cl = left_enc.getValue()
        cr = right_enc.getValue()
        dl = (cl - prev_left)  * WHEEL_RADIUS
        dr = (cr - prev_right) * WHEEL_RADIUS
        dd = (dl + dr) / 2.0
        odom_x += dd * math.cos(odom_angle)
        odom_y += dd * math.sin(odom_angle)
        prev_left, prev_right = cl, cr
    elif gps:
        pos = gps.getValues()
        odom_x, odom_y = pos[0], pos[1]

    return odom_x, odom_y, odom_angle

# ============================================================
#  Communication — binary pack/unpack with getBytes()
# ============================================================
def broadcast_state(x, y, dist_pipe, my_state):
    if not emitter:
        return
    state_map = {STATE_WANDER: 0, STATE_ORBIT: 1, STATE_DONE: 2, STATE_FOLLOW: 3}
    sb  = state_map.get(my_state, 0)
    msg = struct.pack("fffB", x, y, dist_pipe, sb)
    emitter.send(msg)

def receive_neighbor():
    global neighbor_x, neighbor_y, neighbor_dist_pipe, neighbor_state
    if not receiver:
        return
    state_map = {0: STATE_WANDER, 1: STATE_ORBIT, 2: STATE_DONE, 3: STATE_FOLLOW}
    best_dist = float('inf')
    while receiver.getQueueLength() > 0:
        try:
            # Use getBytes() for binary data — avoids UTF-8 decode error
            data = bytes(receiver.getBytes())
            rx, ry, rdist, rsb = struct.unpack("fffB", data)
            d = math.sqrt((odom_x - rx)**2 + (odom_y - ry)**2)
            if 0.01 < d < best_dist:
                best_dist          = d
                neighbor_x         = rx
                neighbor_y         = ry
                neighbor_dist_pipe = rdist
                neighbor_state     = state_map.get(rsb, STATE_WANDER)
        except Exception:
            pass
        receiver.nextPacket()

# ============================================================
#  Obstacle avoidance
# ============================================================
def obstacle_avoidance(val):
    front = max(val[0], val[7])
    right = max(val[1], val[2])
    left  = max(val[5], val[6])
    if front > OBSTACLE_THRESH:
        return (-2.0, 4.0) if val[0] > val[7] else (4.0, -2.0)
    if right > OBSTACLE_THRESH:
        return (BASE_SPEED * 0.5, BASE_SPEED * 1.4)
    if left > OBSTACLE_THRESH:
        return (BASE_SPEED * 1.4, BASE_SPEED * 0.5)
    return None

# ============================================================
#  Orbit
# ============================================================
def orbit_pipe(x, y, heading):
    dx = x - TARGET_X
    dy = y - TARGET_Y
    dist = math.sqrt(dx*dx + dy*dy)
    if dist < 0.001:
        return 2.0, -2.0
    rx, ry = dx / dist, dy / dist
    tx, ty = -ry, rx
    radial_error = dist - ORBIT_RADIUS
    goal_x = tx - 1.5 * radial_error * rx
    goal_y = ty - 1.5 * radial_error * ry
    goal_angle  = math.atan2(goal_y, goal_x)
    angle_error = goal_angle - heading
    while angle_error >  math.pi: angle_error -= 2 * math.pi
    while angle_error < -math.pi: angle_error += 2 * math.pi
    turn = max(-4.0, min(4.0, 5.0 * angle_error))
    return 3.0 - turn, 3.0 + turn

def count_orbit(x, y):
    global last_angle, total_angle_sum, orbit_count
    current_angle = math.atan2(y - TARGET_Y, x - TARGET_X)
    if last_angle is None:
        last_angle = current_angle
        return False
    delta = current_angle - last_angle
    while delta >  math.pi: delta -= 2 * math.pi
    while delta < -math.pi: delta += 2 * math.pi
    total_angle_sum += delta
    last_angle = current_angle
    orbit_count = int(abs(total_angle_sum) / (2 * math.pi))
    return orbit_count >= MAX_ORBITS

# ============================================================
#  Leader-Follower
# ============================================================
def i_am_leader(my_dist):
    if neighbor_dist_pipe is None:
        return True
    return my_dist <= neighbor_dist_pipe

def follow_leader(x, y, heading):
    if neighbor_x is None:
        return BASE_SPEED, BASE_SPEED
    ldx   = neighbor_x - TARGET_X
    ldy   = neighbor_y - TARGET_Y
    ldist = math.sqrt(ldx*ldx + ldy*ldy) + 1e-6
    follow_x = neighbor_x + (ldx / ldist) * FOLLOW_DISTANCE
    follow_y = neighbor_y + (ldy / ldist) * FOLLOW_DISTANCE
    gx = follow_x - x
    gy = follow_y - y
    dist_to_goal = math.sqrt(gx*gx + gy*gy)
    if dist_to_goal < 0.05:
        return 0.0, 0.0
    goal_angle  = math.atan2(gy, gx)
    angle_error = goal_angle - heading
    while angle_error >  math.pi: angle_error -= 2 * math.pi
    while angle_error < -math.pi: angle_error += 2 * math.pi
    turn  = max(-4.0, min(4.0, 4.0 * angle_error))
    speed = min(BASE_SPEED, dist_to_goal * 10)
    return speed - turn, speed + turn

# ============================================================
#  Main loop
# ============================================================
while robot.step(timestep) != -1:
    step_count += 1

    x, y, heading = update_odometry()
    val = get_ps()

    dx        = x - TARGET_X
    dy        = y - TARGET_Y
    dist_pipe = math.sqrt(dx*dx + dy*dy)

    broadcast_state(x, y, dist_pipe, state)
    receive_neighbor()

    leader = i_am_leader(dist_pipe)

    # State transitions
    if state == STATE_WANDER:
        if dist_pipe < ORBIT_RADIUS * 1.8 and not orbit_done and leader:
            state = STATE_ORBIT
            last_angle = None
            total_angle_sum = 0.0
            orbit_count = 0
        elif not leader:
            state = STATE_FOLLOW

    elif state == STATE_ORBIT:
        if not leader:
            state = STATE_FOLLOW
        elif count_orbit(x, y):
            orbit_done = True
            state = STATE_DONE

    elif state == STATE_DONE:
        if dist_pipe > ORBIT_RADIUS * 5.0:
            orbit_done = False
            state = STATE_WANDER

    elif state == STATE_FOLLOW:
        if leader:
            state = STATE_WANDER

    # Behavior
    if state == STATE_ORBIT:
        lv, rv = orbit_pipe(x, y, heading)
        set_motors(lv, rv)

    elif state == STATE_FOLLOW:
        avoid = obstacle_avoidance(val)
        if avoid:
            set_motors(avoid[0], avoid[1])
        else:
            lv, rv = follow_leader(x, y, heading)
            set_motors(lv, rv)

    elif state == STATE_DONE:
        avoid = obstacle_avoidance(val)
        if avoid:
            set_motors(avoid[0], avoid[1])
        else:
            set_motors(BASE_SPEED, BASE_SPEED)

    else:  # WANDER
        avoid = obstacle_avoidance(val)
        if avoid:
            set_motors(avoid[0], avoid[1])
        elif step_count % 180 == 0:
            d = random.choice([-1, 1])
            set_motors(BASE_SPEED * d * 0.4, -BASE_SPEED * d * 0.4)
        else:
            noise = random.uniform(-0.4, 0.4)
            set_motors(BASE_SPEED + noise, BASE_SPEED - noise)