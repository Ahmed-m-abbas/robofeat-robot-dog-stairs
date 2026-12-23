"""Spot climbs stairs, one planned step at a time. Metres and radians."""
from math import acos, atan2, cos, floor, hypot, pi, sin

from controller import Supervisor

# ---------- 1. numbers to change ----------
STEP_HEIGHT = 0.15
STEP_DEPTH = 0.30
STEPS = 8
BODY_HEIGHT = 0.45
FOOT_LIFT = 0.07
LEAN = 0.0          # move the body forward (+) or back (-)

# ---------- 2. connect to the robot ----------
robot = Supervisor()
dt = int(robot.getBasicTimeStep())
LEGS = ["front left", "front right", "rear left", "rear right"]
JOINTS = ["shoulder abduction", "shoulder rotation", "elbow"]
motors = [[robot.getDevice(f"{leg} {joint} motor") for joint in JOINTS]
          for leg in LEGS]
sensors = [[robot.getDevice(f"{leg} {joint} sensor") for joint in JOINTS]
           for leg in LEGS]
gps = robot.getDevice("gps")
imu = robot.getDevice("inertial unit")
for device in [gps, imu] + sum(sensors, []):
    device.enable(dt)

# ---------- 3. build the world ----------
START = 0.9         # where the first step begins
world = robot.getRoot().getField("children")


def add_box(name, x, z, length, width, height, colour):
    world.importMFNodeFromString(-1, f"""Solid {{
      translation {x} 0 {z}  name "{name}"
      children [ Shape {{
        appearance PBRAppearance {{ baseColor {colour} roughness 1 metalness 0 }}
        geometry Box {{ size {length} {width} {height} }} }} ]
      boundingObject Box {{ size {length} {width} {height} }} }}""")


world.importMFNodeFromString(-1, """DirectionalLight {
  direction 0.5 0.6 -1  intensity 2.5  ambientIntensity 0.6  castShadows TRUE }""")
camera = world.getMFNode(1)
camera.getField("position").setSFVec3f([0.7, -6.4, 2.3])
camera.getField("orientation").setSFRotation([-0.102, 0.120, 0.988, 1.421])
add_box("floor", 2, -0.05, 16, 8, 0.1, "0.30 0.36 0.42")
for n in range(STEPS):
    height = STEP_HEIGHT * (n + 1)
    length = STEP_DEPTH if n < STEPS - 1 else 3.0
    x = START + n * STEP_DEPTH + length / 2
    add_box(f"step {n + 1}", x, height / 2, length, 2, height, "0.85 0.72 0.50")


def ground(x):
    """Height of the floor or the step at x."""
    n = floor((x - START) / STEP_DEPTH) + 1
    return STEP_HEIGHT * max(0, min(STEPS, n))


# ---------- 4. leg maths ----------
UPPER, LOWER = 0.3676, 0.3525           # lengths of the two leg parts
UPPER_ZERO, LOWER_ZERO = -0.519, 0.693  # their angles when the motors are at 0
SIDE = 0.113                            # from the shoulder to the leg, sideways
FOOT = 0.035                            # radius of the foot
HIPS = [(0.3635, 0.0528), (0.3635, -0.0528), (-0.3084, 0.0528), (-0.3084, -0.0528)]
HIP_Z = 0.012
LIMITS = [(-0.6, 0.5), (-1.7, 1.7), (-0.45, 1.6)]


def move_leg(leg, body, foot):
    """Turn the three motors so that the foot is at this place in the world."""
    x, y, z = (foot[k] - body[k] for k in range(3))
    tilt = body[3]
    x, z = cos(tilt) * x + sin(tilt) * z, cos(tilt) * z - sin(tilt) * x
    x, y, z = x - HIPS[leg][0], y - HIPS[leg][1], z - HIP_Z
    side = SIDE if leg % 2 == 0 else -SIDE
    down = max(0.05, y * y + z * z - side * side) ** 0.5
    out = atan2(-down, side) - atan2(z, y)
    bend = (x * x + down * down - UPPER ** 2 - LOWER ** 2) / (2 * UPPER * LOWER)
    bend = acos(max(-1, min(1, bend)))
    swing = atan2(x, down) - atan2(LOWER * sin(bend), UPPER + LOWER * cos(bend))
    angles = [out, swing - UPPER_ZERO, bend - (LOWER_ZERO - UPPER_ZERO)]
    for motor, angle, (low, high) in zip(motors[leg], angles, LIMITS):
        motor.setPosition(max(low, min(high, angle)))


def find_feet():
    """Measure where the body and the feet really are."""
    body = gps.getValues() + [-imu.getRollPitchYaw()[1]]
    tilt, feet = body[3], []
    for leg in range(4):
        out, swing, bend = (s.getValue() for s in sensors[leg])
        a = swing + UPPER_ZERO
        b = a + bend + LOWER_ZERO - UPPER_ZERO
        side = SIDE if leg % 2 == 0 else -SIDE
        down = UPPER * cos(a) + LOWER * cos(b)
        x = HIPS[leg][0] + UPPER * sin(a) + LOWER * sin(b)
        y = HIPS[leg][1] + cos(out) * side - sin(out) * down
        z = HIP_Z - sin(out) * side - cos(out) * down
        x, z = cos(tilt) * x - sin(tilt) * z, sin(tilt) * x + cos(tilt) * z
        feet.append([body[0] + x, body[1] + y, body[2] + z])
    return body, feet


# ---------- 5. balance ----------
def room(x, y, triangle):
    """Distance from the point to the nearest edge. Negative: outside."""
    edges = []
    for k in range(3):
        (ax, ay), (bx, by), (cx, cy) = (triangle[(k + i) % 3][:2] for i in range(3))
        size = hypot(bx - ax, by - ay)
        inside = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        here = (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        edges.append(here / size * (1 if inside > 0 else -1))
    return min(edges)


def balanced_body(feet, lifted):
    """Body place that keeps the weight above the three feet on the ground."""
    x, y, z = (sum(f[k] for f in feet) / 4 for k in range(3))
    rise = feet[0][2] + feet[1][2] - feet[2][2] - feet[3][2]
    slope = atan2(rise, feet[0][0] + feet[1][0] - feet[2][0] - feet[3][0])
    triangle = [f for n, f in enumerate(feet) if n != lifted]
    goal_x, goal_y = (sum(f[k] for f in triangle) / 3 for k in range(2))
    new_x, new_y, part = x, y, 0
    while room(new_x, new_y, triangle) < 0.05 and part < 1:
        part += 0.05
        new_x, new_y = x + part * (goal_x - x), y + part * (goal_y - y)
    z += (new_x - x) * sin(slope) / cos(slope) - FOOT + BODY_HEIGHT
    return [new_x - 0.02 + LEAN, new_y, z, slope]


# ---------- 6. move ----------
def smooth(u):
    return 0.5 - 0.5 * cos(pi * max(0, min(1, u)))


def between(a, b, u):
    return [p + (q - p) * u for p, q in zip(a, b)]


def hold(body, feet):
    for leg in range(4):
        move_leg(leg, body, feet[leg])
    if robot.step(dt) == -1:
        raise SystemExit


def shift_weight(leg):
    """Look where the feet are, then move the body over the other three."""
    body, seen = find_feet()
    feet = [[x, y, ground_level(z)] for x, y, z in seen]
    goal = balanced_body(feet, leg)
    ticks = 400 // dt
    for k in range(1, ticks + 1):
        u = min(1, 2 * k / ticks)
        hold(between(body, goal, smooth(k / ticks)),
             [between(a, b, u) for a, b in zip(seen, feet)])
    return goal, feet


def ground_level(z):
    """The step that is nearest to this foot."""
    return round((z - FOOT) / STEP_HEIGHT) * STEP_HEIGHT + FOOT


def step(leg, body, feet):
    """Lift one foot, carry it over the edge, put it on the next step."""
    old = feet[leg]
    n = floor((old[0] - START) / STEP_DEPTH + 0.75)
    x = START + (n + 0.5) * STEP_DEPTH
    new = [x, 0.2 if leg % 2 == 0 else -0.2, ground(x) + FOOT]
    top = max(old[2], new[2]) + FOOT_LIFT
    ticks = 500 // dt
    for k in range(1, ticks + 1):
        u = k / ticks
        foot = between(old, new, smooth((u - 0.2) / 0.6))
        if u < 0.6:
            foot[2] = old[2] + (top - old[2]) * smooth(u / 0.45)
        else:
            foot[2] = top + (new[2] - top) * smooth((u - 0.6) / 0.4)
        hold(body, feet[:leg] + [foot] + feet[leg + 1:])


feet = [[0.40, 0.2, FOOT], [0.40, -0.2, FOOT],
        [-0.27, 0.2, FOOT], [-0.27, -0.2, FOOT]]
for k in range(1000 // dt):
    hold([0.045, 0, BODY_HEIGHT, 0], feet)
while gps.getValues()[0] < START + STEPS * STEP_DEPTH + 0.3:
    for leg in (2, 0, 3, 1):
        body, feet = shift_weight(leg)
        step(leg, body, feet)
print("Spot is at the top!")
