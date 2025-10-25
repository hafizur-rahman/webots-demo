# -------------------------------------------------------------
#  keyboard.py   (Python version)
#  Move an e‑puck with the arrow keys
# -------------------------------------------------------------
#  Install Webots (≥2024.1) → it comes with a Python wrapper
#  Place this file in the controller directory that is set for
#  the robot in the world file (e.g. …/webots/projects/samples/
#  curriculum/controllers/keyboard)
# -------------------------------------------------------------

import math
from controller import Robot, Keyboard

TIME_STEP = 64           # must match the world physicsTimeStep
SPEED     = 4.0          # rad/s  – the forward speed of each wheel
MAX_SPEED = 6.28

def main():
    robot = Robot()                 # create the robot instance
    left_motor  = robot.getDevice("left wheel motor")
    right_motor = robot.getDevice("right wheel motor")
    
    left_motor.setPosition(float('inf'))
    right_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    # the keyboard returns one key per step, 0 if no key pressed
    keyboard = Keyboard()
    keyboard.enable(TIME_STEP)               # 0 → return immediately

    leftSpeed  = 0.5 * MAX_SPEED
    rightSpeed = 0.5 * MAX_SPEED
        
    while robot.step(TIME_STEP) != -1:
        leftSpeed = abs(leftSpeed)
        rightSpeed = abs(rightSpeed)
    
        key = keyboard.getKey()      # read the most recent key
    
        # --- Forward / backward ----------------------------------
        if key == Keyboard.UP:
            leftSpeed  = min(leftSpeed + 0.1 * MAX_SPEED, MAX_SPEED)
            rightSpeed = min(rightSpeed + 0.1 * MAX_SPEED, MAX_SPEED)
        elif key == Keyboard.DOWN:
            leftSpeed  = max(leftSpeed - 0.1 * MAX_SPEED, 0)
            rightSpeed = max(rightSpeed - 0.1 * MAX_SPEED, 0)

        # --- Turning ---------------------------------------------
        if key == Keyboard.LEFT:
            # turn left
            leftSpeed  = -leftSpeed
        elif key == Keyboard.RIGHT:
            # turn right
            rightSpeed = -rightSpeed
        
        # write actuators inputs
        left_motor.setVelocity(leftSpeed)
        right_motor.setVelocity(rightSpeed)

    # cleanup is optional – Webots calls it automatically
    # robot.cleanup()


if __name__ == "__main__":
    main()
