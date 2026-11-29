from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Direction, Port
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

hub = PrimeHub()

left = Motor(port=Port.B, positive_direction=Direction.COUNTERCLOCKWISE)
right = Motor(port=Port.D, positive_direction=Direction.CLOCKWISE)
robot = DriveBase(left_motor=left, right_motor=right, wheel_diameter=56, axle_track=120)
robot.use_gyro(True)

arm = Motor(port=Port.E, positive_direction=Direction.COUNTERCLOCKWISE)

left_sensor = ColorSensor(port=Port.A)
right_sensor = ColorSensor(port=Port.C)

ARM_SPEED = 1000
KP = 2
SPEED = 100
BLACK_THRESHOLD = 30


def normalize_angle(angle_deg):
    return (angle_deg + 180) % 360 - 180


def turn_to_heading(target_heading, turn_rate=80, tolerance_deg=2.0, timeout_ms=3000):
    robot.settings(straight_speed=SPEED, turn_rate=turn_rate)
    timer = StopWatch()

    while timer.time() < timeout_ms:
        error = normalize_angle(target_heading - hub.imu.heading())
        if abs(error) <= tolerance_deg:
            break
        robot.turn(error)
        wait(10)

    robot.brake()


def stretch_arm():
    arm.run_target(ARM_SPEED, 22000)


def half_stretch_arm():
    arm.run_target(ARM_SPEED, 14000)


def retract_arm():
    arm.run_target(ARM_SPEED, -3000)


def reset_arm():
    arm.run_target(ARM_SPEED, 0)


def line_following(speed=SPEED, kp=KP):
    error = left_sensor.reflection() - right_sensor.reflection()
    correction = error * kp
    robot.drive(speed, correction)
    wait(10)


def move_target_zero(duration_ms, speed=SPEED, kp=2):
    timer = StopWatch()

    while timer.time() < duration_ms:
        error = normalize_angle(-hub.imu.heading())
        correction = error * kp

        robot.drive(speed, correction)
        wait(10)

    robot.brake()


def starting():
    arm.reset_angle()

    wait(1000)
    hub.imu.reset_heading(0)
    robot.settings(straight_speed=SPEED, turn_rate=80)

    while hub.imu.heading() > -52:
        robot.drive(SPEED, -45)
        wait(10)

    robot.straight(30)

    line_timer = StopWatch()
    while right_sensor.reflection() > BLACK_THRESHOLD and line_timer.time() < 4000:
        robot.drive(SPEED, 0)
        wait(10)

    while hub.imu.heading() < -3:
        robot.drive(SPEED, 48)
        wait(10)

    robot.brake()
    robot.straight(50)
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
        line_following()

    robot.brake()
    robot.settings(straight_speed=SPEED, turn_rate=120)

    move_target_zero(3000, 200)

    robot.straight(-15)
    robot.drive(200, 0)
    wait(1000)
    robot.brake()

    turn_to_heading(0, turn_rate=120)
    arm.run_target(ARM_SPEED, 8000)


def return_to_base():
    wait(500)
    robot.settings(straight_speed=SPEED, turn_rate=80)
    turn_to_heading(0, turn_rate=80)

    half_stretch_arm()
    robot.straight(-470)

    robot.brake()

    retract_arm()
    turn_to_heading(-35, turn_rate=80)
    robot.straight(-550)
    reset_arm()


def main():
    starting()
    collect_patients()
    return_to_base()


main()
