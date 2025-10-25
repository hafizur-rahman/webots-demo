# -------------------------------------------------------------------------------
#  auto_driver.py
#  -------------------------------------------------------------------------------
#  Author : Webots official example (converted to Python)
#  Description : 2‑axis driver controller that follows a yellow line and
#                 avoids obstacles with a SICK LMS 291 (Lidar).  GPS and
#                 a display are optional.
# -------------------------------------------------------------------------------

from controller import Robot
import math
import struct
from vehicle import Driver

# -------------------------------------------------------------------------------
#  Constants
# -------------------------------------------------------------------------------
TIME_STEP     = 50                 # main simulation step (ms)
UNKNOWN       = 99999.99           # "no line / no obstacle" flag
FILTER_SIZE   = 3                  # simple moving average for line angle
HALF_AREA     = 20                 # degrees to look around the middle of the SICK

KP = 0.25
KI = 0.006
KD = 2

# -------------------------------------------------------------------------------
#  Global variables (initialisation)
# -------------------------------------------------------------------------------
# device availability flags
enable_collision_avoidance = True
enable_display             = True
has_gps                    = True
has_camera                 = True

# camera properties
camera_width  = 0
camera_height = 0
camera_fov    = 0.0

# lidar properties
sick_width  = 0
sick_fov    = 0.0

# GPS
gps_coords = [0.0, 0.0, 0.0]    # X, Y, Z
gps_speed  = 0.0

# Display
speedometer_image = None

# Drive variables
speed = 0.0

autodrive        = True
brake_intensity  = 0.0
steering_angle   = 0.0
manual_steering  = 0.0
manual_speed     = 0.0

# PID variables
old_value_pid   = 0.0
integral_pid    = 0.0
pid_need_reset  = False

# Filter state
filter_first_call = True
filter_old_value  = [0.0] * FILTER_SIZE

wbu_driver = Driver()

# -------------------------------------------------------------------------------
#  Helper functions
# -------------------------------------------------------------------------------
def print_help():
    """Print the short help on the console."""
    print("\n")
    print("  50 km/h set as initial cruise speed")
    print("  press 'S' to set speed 50 km/h")
    print("  press 'H' to turn on hazard flashers")
    print("  press 'D' to turn on dipped beams")
    print("  press 'A' to turn on anti‑fog lights")
    print("  press 'W' to turn on wipers (slow)")
    print("\n")
    print("  Keyboard control:")
    print("    '+' or '-' : increase/decrease speed")
    print("    'z'       : left turn")
    print("    'x'       : right turn")
    print("    's'       : stop")
    print("    'S'       : start")
    print("    '1'       : hazard flashers on")
    print("    '2'       : hazard flashers off")
    print("    '3'       : wipers off")
    print("    '4'       : wipers on")
    print("\n")


def set_autodrive(on_off):
    """Enable or disable autodrive mode."""
    global autodrive, steering_angle, pid_need_reset
    autodrive = on_off
    if not autodrive:
        print("  Manual mode active.")
    else:
        print("  Autodrive mode active.")
        pid_need_reset = True  # reset PID when we switch back to auto


def set_speed(kmh):
    """Set cruise speed, clamped to 0–260 km/h."""
    global steering_angle, pid_need_reset, speed
    if kmh > 260.0:
        kmh = 260.0
    if kmh < 0.0:
        kmh = 0.0

    speed = kmh

    wbu_driver.setCruisingSpeed(speed)

    # If we change the speed abruptly, reset the PID
    pid_need_reset = True


def set_steering_angle(wheel_angle):
    """Apply steering limits and update driver."""
    global steering_angle, pid_need_reset

    # Clamp change to 0.05 rad per step
    if abs(wheel_angle - steering_angle) > 0.05:
        wheel_angle = steering_angle + 0.05 * math.copysign(1, wheel_angle - steering_angle)

    steering_angle = wheel_angle
    wbu_driver.setSteeringAngle(steering_angle)


def change_manual_steer_angle(inc):
    """Change the manual steering angle by inc (radians)."""
    global manual_steering
    manual_steering += inc
    print(f"  Manual steering set to {manual_steering:.3f} rad")


def check_keyboard():
    """Read the keyboard and act on it."""
    global keyboard
    key = keyboard.getKey()
    if key == 0:
        return

    # The C code uses ASCII values; in Python they are already ints.
    if key == 43:          # '+'
        set_speed(speed + 10.0)
    elif key == 45:        # '-'
        set_speed(speed - 10.0)
    elif key == 122:       # 'z'
        change_manual_steer_angle(-0.05)
    elif key == 120:       # 'x'
        change_manual_steer_angle(+0.05)
    elif key == 115:       # 's'
        wbu_driver.setBrakeIntensity(0.4)
    elif key == 83:        # 'S'
        set_autodrive(True)
    elif key == 104:       # 'h'
        wbu_driver.setHazardFlashers(True)
    elif key == 100:       # 'd'
        wbu_driver.setDippedBeams(True)
    elif key == 97:        # 'a'
        wbu_driver.setAntifogLights(True)
    elif key == 119:       # 'w'
        wbu_driver.setWiperMode(1)   # SLOW
    # Add more keys if needed


def color_diff(a, b):
    """Return the sum of absolute differences of three channels."""
    return sum(abs(int(a[i]) - int(b[i])) for i in range(3))


def calc_steering_angle(image):
    """Return the angle of the yellow road line or UNKNOWN."""
    global camera_width, camera_height, camera_fov

    num_pixels = camera_width * camera_height
    REF = (95, 187, 203)          # road yellow in BGR (BGRA in image)
    sumx = 0
    pixel_count = 0

    for i in range(0, len(image), 4):
        b, g, r, a = struct.unpack_from('BBBB', image, i)
        if color_diff((b, g, r), REF) < 30:
            sumx += i // 4 % camera_width
            pixel_count += 1

    if pixel_count == 0:
        return UNKNOWN

    y_ave = float(sumx) /(pixel_count * camera_width) 
    steer_angle = (y_ave - 0.2) * camera_fov
    
    # print("dev=%g y_ave=%g sumx=%d pixel_count=%d" % (dev, y_ave, sumx, pixel_count))
    
    return steer_angle
            

def filter_angle(new_value):
    """Simple moving‑average filter for the line angle."""
    global filter_first_call, filter_old_value

    if filter_first_call or new_value == UNKNOWN:
        filter_first_call = False
        filter_old_value = [0.0] * FILTER_SIZE
    else:
        # shift values left
        filter_old_value = filter_old_value[1:] + [new_value]

    if new_value == UNKNOWN:
        return UNKNOWN

    return sum(filter_old_value) / FILTER_SIZE


def process_sick_data(sick_data, obstacle_dist):
    """Return the obstacle angle and set obstacle_dist."""
    global sick_width, sick_fov
    if len(sick_data) == 0:
        return UNKNOWN

    half_area = 20
    collision_count = 0
    sumx = 0
    dist_sum = 0.0

    for x in range(sick_width // 2 - half_area,
                   sick_width // 2 + half_area):
        rng = sick_data[x]
        if rng < 20.0:
            sumx += x
            collision_count += 1
            dist_sum += rng

    if collision_count == 0:
        obstacle_dist[0] = 0.0
        return UNKNOWN

    obstacle_dist[0] = dist_sum / collision_count
    obstacle_angle = ((sumx / collision_count) / sick_width - 0.5) * sick_fov

    print(f"obstacle_dist: {obstacle_dist[0]}, obstacle angle: {obstacle_angle}")

    return obstacle_angle 


def update_display():
    """Draw the speedometer and GPS info on the display."""
    global display, speedometer_image, gps_coords, gps_speed
    if display is None:
        return

    NEEDLE_LENGTH = 50.0
    # background
    display.imagePaste(speedometer_image, 0, 0, 0)

    # needle
    current_speed = wbu_driver.getCurrentSpeed()
    if not math.isfinite(current_speed):
        current_speed = 0.0
    alpha = current_speed / 260.0 * 3.72 - 0.27
    x = -NEEDLE_LENGTH * math.cos(alpha)
    y = -NEEDLE_LENGTH * math.sin(alpha)
    display.drawLine(100, 95, 100 + int(x), 95 + int(y))

    # text
    txt = f"GPS coords: {gps_coords[0]:.1f} {gps_coords[2]:.1f}"
    display.drawText(txt, 10, 130)
    txt = f"GPS speed:  {gps_speed:.1f}"
    display.drawText(txt, 10, 140)


def compute_gps_speed():
    """Update global GPS variables."""
    global gps_coords, gps_speed
    if gps is None:
        return
    vals = gps.getValues()
    gps_coords = list(vals)
    gps_speed = gps.getSpeed() * 3.6          # m/s to km/h


def applyPID(yellow_line_angle):
    """Compute steering correction from a PID controller."""
    global old_value_pid, integral_pid, pid_need_reset

    if pid_need_reset:
        old_value_pid = yellow_line_angle
        integral_pid = 0.0
        pid_need_reset = False

    diff = yellow_line_angle - old_value_pid

    # anti‑windup
    if math.copysign(1, yellow_line_angle) != math.copysign(1, old_value_pid):
        integral_pid = 0.0

    # integral limit
    if -30.0 < integral_pid < 30.0:
        integral_pid += yellow_line_angle

    old_value_pid = yellow_line_angle
    return KP * yellow_line_angle + KI * integral_pid + KD * diff


# -------------------------------------------------------------------------------
#  Main
# -------------------------------------------------------------------------------
# robot = Robot()

# Basic time step
basic_time_step = wbu_driver.getBasicTimeStep()

# ------------------------------------------------------------
#  Initialize devices
# ------------------------------------------------------------
camera = wbu_driver.getDevice("camera")
camera.enable(TIME_STEP)
camera_width  = camera.getWidth()
camera_height = camera.getHeight()
camera_fov    = camera.getFov()

lidar = wbu_driver.getDevice("Sick LMS 291")
lidar.enable(TIME_STEP)
sick_width = lidar.getHorizontalResolution()
sick_range = lidar.getMaxRange()
sick_fov   = lidar.getFov()

gps = wbu_driver.getDevice("gps")
gps.enable(TIME_STEP)

display = wbu_driver.getDevice("display")
display.attachCamera(camera)
speedometer_image = display.imageLoad("speedometer.png")

# ------------------------------------------------------------
#  Start the car
# ------------------------------------------------------------
set_speed(50.0)   # km/h

wbu_driver.setHazardFlashers(True)
wbu_driver.setDippedBeams(True)
wbu_driver.setAntifogLights(True)
wbu_driver.setWiperMode(1)     # 1 == SLOW

print_help()

# Enable keyboard
keyboard = wbu_driver.getKeyboard()
keyboard.enable(TIME_STEP)

# ------------------------------------------------------------
#  Main loop
# ------------------------------------------------------------
i = 0
sensor_update_cycle = TIME_STEP // basic_time_step

while wbu_driver.step() != -1:
    # --- user input ---------------------------------------------------
    check_keyboard()

    # --- sensor update ------------------------------------------------
    if i % sensor_update_cycle == 0:
        camera_image = None
        sick_data = None

        if has_camera:
            camera_image = camera.getImage()
        if enable_collision_avoidance:
            sick_data = lidar.getRangeImage()

        # ---------------------------------------------------------------
        #  Autodrive logic
        # ---------------------------------------------------------------
        if autodrive and has_camera:
            yellow_line_angle = filter_angle(calc_steering_angle(camera_image))
            obstacle_dist = [0.0]
            obstacle_angle = UNKNOWN
            if enable_collision_avoidance:
                obstacle_angle = process_sick_data(sick_data, obstacle_dist)
            else:
                obstacle_angle = UNKNOWN
                obstacle_dist[0] = 0.0

            if enable_collision_avoidance and obstacle_angle != UNKNOWN and obstacle_dist[0] > 0.0:
                wbu_driver.setBrakeIntensity(0.0)

                obstacle_steering = steering_angle
                if 0.0 < obstacle_angle < 0.4:
                    obstacle_steering = steering_angle + (obstacle_angle - 0.25) / obstacle_dist[0]
                elif obstacle_angle > -0.4:
                    obstacle_steering = steering_angle + (obstacle_angle + 0.25) / obstacle_dist[0]

                steer = steering_angle
                if yellow_line_angle != UNKNOWN:
                    line_steer = applyPID(yellow_line_angle)
                    # choose the more conservative steering
                    if obstacle_steering > 0 and line_steer > 0:
                        steer = obstacle_steering if obstacle_steering > line_steer else line_steer
                    elif obstacle_steering < 0 and line_steer < 0:
                        steer = obstacle_steering if obstacle_steering < line_steer else line_steer
                else:
                    pid_need_reset = True

                set_steering_angle(steer)

            elif yellow_line_angle != UNKNOWN:
                wbu_driver.setBrakeIntensity(0.0)

                #set_speed(min(50.0, speed + 10.0))
                set_steering_angle(applyPID(yellow_line_angle))
            else:
                wbu_driver.setBrakeIntensity(0.4)
                pid_need_reset = True

        # GPS and display updates
        if has_gps:
            compute_gps_speed()
        if enable_display:
            update_display()

    i += 1

# ------------------------------------------------------------
#  Cleanup
# ------------------------------------------------------------

