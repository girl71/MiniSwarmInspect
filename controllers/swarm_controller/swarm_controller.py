from controller import Robot
import math
import random

robot = Robot()
timestep = int(robot.getBasicTimeStep())

leftMotor = robot.getDevice('left wheel motor')
rightMotor = robot.getDevice('right wheel motor')
leftMotor.setPosition(float('inf'))
rightMotor.setPosition(float('inf'))

gps = robot.getDevice("gps")
gps.enable(timestep)

ps = []
for i in range(8):
    sensor = robot.getDevice(f'ps{i}')
    sensor.enable(timestep)
    ps.append(sensor)

# ==================== Settings ====================
BASE_SPEED      = 5.5
TARGET_X        = 0.37
TARGET_Y        = 0.0
ORBIT_RADIUS    = 0.15
OBSTACLE_THRESH = 100
MAX_ORBITS      = 2       # number of full orbits before returning to wander

WHEEL_DISTANCE  = 0.052

STATE_WANDER    = 'wander'
STATE_ORBIT     = 'orbit'
STATE_DONE      = 'done'   # finished orbiting, go away
state           = STATE_WANDER
step_count      = 0

prev_x      = None
prev_y      = None
robot_angle = 0.0

# Orbit tracking
orbit_count      = 0       # how many full orbits completed
last_angle       = None    # previous angle around pipe
total_angle_sum  = 0.0     # accumulated angle (radians)
orbit_done       = False   # True once MAX_ORBITS reached

def set_motors(left, right):
    MAX = 6.28
    leftMotor.setVelocity(max(-MAX, min(MAX, left)))
    rightMotor.setVelocity(max(-MAX, min(MAX, right)))

def get_ps():
    return [p.getValue() for p in ps]

def obstacle_avoidance(val):
    front = max(val[0], val[7])
    right = max(val[1], val[2])
    left  = max(val[5], val[6])

    if front > OBSTACLE_THRESH:
        if val[0] > val[7]:
            return (-2.0, 4.0)
        else:
            return (4.0, -2.0)
    if right > OBSTACLE_THRESH:
        return (BASE_SPEED * 0.5, BASE_SPEED * 1.4)
    if left > OBSTACLE_THRESH:
        return (BASE_SPEED * 1.4, BASE_SPEED * 0.5)
    return None

def orbit_pipe(x, y, heading):
    dx = x - TARGET_X
    dy = y - TARGET_Y
    dist = math.sqrt(dx*dx + dy*dy)

    if dist < 0.001:
        return 2.0, -2.0

    rx = dx / dist
    ry = dy / dist
    tx = -ry
    ty =  rx

    radial_error = dist - ORBIT_RADIUS
    k_radial = 1.5

    goal_x = tx - k_radial * radial_error * rx
    goal_y = ty - k_radial * radial_error * ry

    goal_angle = math.atan2(goal_y, goal_x)

    angle_error = goal_angle - heading
    while angle_error >  math.pi: angle_error -= 2 * math.pi
    while angle_error < -math.pi: angle_error += 2 * math.pi

    orbit_speed = 3.0
    k_turn = 5.0
    turn = k_turn * angle_error
    turn = max(-4.0, min(4.0, turn))

    return orbit_speed - turn, orbit_speed + turn

def count_orbit(x, y):
    """
    Track total angle swept around the pipe.
    Every 2*pi radians = one full orbit.
    Returns True when MAX_ORBITS completed.
    """
    global last_angle, total_angle_sum, orbit_count

    current_angle = math.atan2(y - TARGET_Y, x - TARGET_X)

    if last_angle is None:
        last_angle = current_angle
        return False

    delta = current_angle - last_angle
    # Normalize to [-pi, pi]
    while delta >  math.pi: delta -= 2 * math.pi
    while delta < -math.pi: delta += 2 * math.pi

    total_angle_sum += delta
    last_angle = current_angle

    orbit_count = int(abs(total_angle_sum) / (2 * math.pi))

    return orbit_count >= MAX_ORBITS

# ==================== Main Loop ====================
while robot.step(timestep) != -1:
    step_count += 1

    pos = gps.getValues()
    x, y = pos[0], pos[1]
    val = get_ps()

    # Update heading from GPS
    if prev_x is not None:
        move_dx = x - prev_x
        move_dy = y - prev_y
        moved = math.sqrt(move_dx**2 + move_dy**2)
        if moved > 2e-4:
            robot_angle = math.atan2(move_dy, move_dx)

    prev_x, prev_y = x, y

    dx = x - TARGET_X
    dy = y - TARGET_Y
    dist_to_pipe = math.sqrt(dx*dx + dy*dy)

    # ---------- State transitions ----------
    if state == STATE_WANDER:
        if dist_to_pipe < ORBIT_RADIUS * 1.8 and not orbit_done:
            state = STATE_ORBIT
            # Reset orbit counters each time we start a new orbit session
            last_angle      = None
            total_angle_sum = 0.0
            orbit_count     = 0

    elif state == STATE_ORBIT:
        if count_orbit(x, y):
            orbit_done = True
            state = STATE_DONE

    elif state == STATE_DONE:
        # Once far enough from pipe, allow orbiting again next visit
        if dist_to_pipe > ORBIT_RADIUS * 5.0:
            orbit_done = False
            state = STATE_WANDER

    # ---------- Behavior ----------
    if state == STATE_ORBIT:
        lv, rv = orbit_pipe(x, y, robot_angle)
        set_motors(lv, rv)

    elif state == STATE_DONE:
        # Drive away from pipe (opposite direction of pipe)
        avoid = obstacle_avoidance(val)
        if avoid:
            set_motors(avoid[0], avoid[1])
        else:
            noise = random.uniform(-0.2, 0.2)
            set_motors(BASE_SPEED + noise, BASE_SPEED - noise)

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
