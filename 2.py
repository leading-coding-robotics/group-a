from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Direction, Port, Stop
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

hub = PrimeHub()

# Drivebase setup
left = Motor(port=Port.B, positive_direction=Direction.COUNTERCLOCKWISE)
right = Motor(port=Port.D, positive_direction=Direction.CLOCKWISE)
robot = DriveBase(left_motor=left, right_motor=right, wheel_diameter=56, axle_track=120)
robot.use_gyro(True)

# Worm-geared arm setup
arm = Motor(port=Port.E, positive_direction=Direction.COUNTERCLOCKWISE)

# Color sensors
left_sensor = ColorSensor(port=Port.A)
right_sensor = ColorSensor(port=Port.C)

# Tunable constants (adjust during adaptation time on the official field)
ARM_SPEED = 1000
LINE_KP = 2.0
GYRO_KP = 2.0
BASE_SPEED = 100
FAST_SPEED = 200
BLACK_THRESHOLD = 30
LOOP_DELAY_MS = 10

# Worm-gear arm target angles (degrees) and generous timeouts (ms)
ARM_HOME = 0
ARM_HALF_STRETCH = 14000
ARM_FULL_STRETCH = 22000
ARM_COLLECT_POS = 8000
ARM_RETRACT_POS = -3000

ARM_FULL_TIMEOUT_MS = 28000
ARM_HALF_TIMEOUT_MS = 20000
ARM_MOVE_TIMEOUT_MS = 15000


def normalize_angle(angle_deg):
    """Wrap any angle in degrees to [-180, 180]."""
    return (angle_deg + 180) % 360 - 180


def move_arm_to(target_angle, speed=ARM_SPEED, timeout_ms=ARM_MOVE_TIMEOUT_MS, then=Stop.HOLD):
    """Move worm-geared arm to target_angle with timeout and stall protection."""
    timer = StopWatch()
    arm.run_target(speed, target_angle, then=then, wait=False)
    wait(100)

    while not arm.control.done():
        if arm.control.stalled() or timer.time() >= timeout_ms:
            arm.stop()
            break
        wait(LOOP_DELAY_MS)


def stretch_arm():
    move_arm_to(ARM_FULL_STRETCH, timeout_ms=ARM_FULL_TIMEOUT_MS)


def half_stretch_arm():
    move_arm_to(ARM_HALF_STRETCH, timeout_ms=ARM_HALF_TIMEOUT_MS)


def retract_arm():
    move_arm_to(ARM_RETRACT_POS, timeout_ms=ARM_MOVE_TIMEOUT_MS)


def reset_arm():
    move_arm_to(ARM_HOME, timeout_ms=ARM_FULL_TIMEOUT_MS)


def turn_to_heading(target_heading, turn_rate=80, tolerance_deg=2.0, timeout_ms=3000):
    """Turn in place toward an absolute IMU heading (in degrees)."""
    robot.settings(straight_speed=BASE_SPEED, turn_rate=turn_rate)
    timer = StopWatch()

    while timer.time() < timeout_ms:
        error = normalize_angle(target_heading - hub.imu.heading())
        if abs(error) <= tolerance_deg:
            break
        robot.turn(error)
        wait(LOOP_DELAY_MS)

    robot.brake()


def line_following(speed=BASE_SPEED, kp=LINE_KP):
    """Follow a line using both color sensors."""
    error = left_sensor.reflection() - right_sensor.reflection()
    correction = error * kp
    robot.drive(speed, correction)
    wait(LOOP_DELAY_MS)


def drive_on_heading(duration_ms, speed=BASE_SPEED, target_heading=0.0, kp=GYRO_KP):
    """Drive forward while holding target_heading via the hub gyro."""
    timer = StopWatch()

    while timer.time() < duration_ms:
        error = normalize_angle(target_heading - hub.imu.heading())
        correction = error * kp
        robot.drive(speed, correction)
        wait(LOOP_DELAY_MS)

    robot.brake()


def starting():
    arm.reset_angle(0)
    wait(1000)

    hub.imu.reset_heading(0)
    robot.settings(straight_speed=BASE_SPEED, turn_rate=80)

    while hub.imu.heading() > -52:
        robot.drive(BASE_SPEED, -45)
        wait(LOOP_DELAY_MS)

    robot.straight(30)

    line_timer = StopWatch()
    while right_sensor.reflection() > BLACK_THRESHOLD and line_timer.time() < 4000:
        robot.drive(BASE_SPEED, 0)
        wait(LOOP_DELAY_MS)

    while hub.imu.heading() < -3:
        robot.drive(BASE_SPEED, 48)
        wait(LOOP_DELAY_MS)

    robot.brake()
    stretch_arm()


def collect_patients():
    follow_timer = StopWatch()
    while not (
        left_sensor.reflection() < BLACK_THRESHOLD
        and right_sensor.reflection() < BLACK_THRESHOLD
    ):
        if follow_timer.time() >= 12000:
            break
        line_following(speed=BASE_SPEED, kp=LINE_KP)

    robot.brake()
    robot.settings(straight_speed=FAST_SPEED, turn_rate=120)

    drive_on_heading(duration_ms=3000, speed=FAST_SPEED, target_heading=0.0, kp=GYRO_KP)

    robot.straight(-15)
    robot.drive(FAST_SPEED, 0)
    wait(1000)
    robot.brake()

    turn_to_heading(0.0, turn_rate=120)
    move_arm_to(ARM_COLLECT_POS, timeout_ms=ARM_MOVE_TIMEOUT_MS)


def return_to_base():
    wait(500)
    robot.settings(straight_speed=BASE_SPEED, turn_rate=80)
    turn_to_heading(0.0, turn_rate=80)

    half_stretch_arm()
    robot.straight(-470)
    robot.brake()

    retract_arm()
    turn_to_heading(-35.0, turn_rate=80)
    robot.straight(-550)
    robot.brake()
    reset_arm()


def main():
    starting()
    collect_patients()
    return_to_base()


if __name__ == "__main__":
    main()
