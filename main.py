#region VEXcode Generated Robot Configuration
from vex import *
import math

brain=Brain()

# Robot configuration code




left_side_motor_a = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)
left_side_motor_b = Motor(Ports.PORT13, GearSetting.RATIO_18_1, True)
left_side = MotorGroup(left_side_motor_a, left_side_motor_b)
right_side_motor_a = Motor(Ports.PORT19, GearSetting.RATIO_18_1, True)
right_side_motor_b = Motor(Ports.PORT20, GearSetting.RATIO_18_1, False)
right_side = MotorGroup(right_side_motor_a, right_side_motor_b)
lift_motor_a = Motor(Ports.PORT5, GearSetting.RATIO_18_1, False)
lift_motor_b = Motor(Ports.PORT6, GearSetting.RATIO_18_1, False)
lift = MotorGroup(lift_motor_a, lift_motor_b)
controller_1 = Controller(PRIMARY)
rotation_7 = Rotation(Ports.PORT17, False)
inertial_8 = Inertial(Ports.PORT15)
claw_solenoid = DigitalOut(brain.three_wire_port.a)
#rotator_piston = DigitalOut(brain.three_wire_port.b)


wait(30, MSEC)


wait(200, MSEC)

#endregion VEXcode Generated Robot Configuration

DRIVE_WHEEL_DIAMETER_IN = 1.0
ODOMETRY_INCHES_PER_DEGREE = math.pi * DRIVE_WHEEL_DIAMETER_IN / 360.0

# "reverse": True means drive to that point backwards (no turning around).
list_of_steps = [
    {"x": 10, "y": 0, "rotation_margin": 4, "distance_margin": 1, "end_rotation": 180},
    {"x": 0, "y": 0, "rotation_margin": 4, "distance_margin": 1, "end_rotation": 180, "reverse": True},
    {"x": 10, "y": 0, "rotation_margin": 4, "distance_margin": 1, "end_rotation": 180},
    {"x": 0, "y": 0, "rotation_margin": 4, "distance_margin": 1, "end_rotation": 180, "reverse": True},
]


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def set_drive_power(left, right):
    left = clamp(left, -100, 100)
    right = clamp(right, -100, 100)
    left_side.set_velocity(left, PERCENT)
    right_side.set_velocity(right, PERCENT)
    left_side.spin(FORWARD)
    right_side.spin(FORWARD)
    if right == 0:
        right_side.stop()
    if left == 0:
        left_side.stop()


class Drivetrain:
    def __init__(self):
        self.claw_toggled = False
        self.crawl = False
        self.a_was_pressed = False
        self.b_was_pressed = False

    def pulley(self):
        if self.R2:
            lift.spin(FORWARD)
        elif self.R1:
            lift.spin(REVERSE)
        else:
            lift.stop()

    def get_controls(self):
        self.right_up = controller_1.axis3.position()
        self.left_up = controller_1.axis2.position()
        self.R2 = controller_1.buttonR2.pressing()
        self.R1 = controller_1.buttonR1.pressing()

        a_is_pressed = controller_1.buttonA.pressing()
        if a_is_pressed and not self.a_was_pressed:
            self.claw_toggled = not self.claw_toggled
        self.a_was_pressed = a_is_pressed

        b_is_pressed = controller_1.buttonB.pressing()
        if b_is_pressed and not self.b_was_pressed:
            self.crawl = not self.crawl
            controller_1.rumble("___")
            controller_1.screen.print("crawl toggled: ", self.crawl)
        self.b_was_pressed = b_is_pressed

    def claw(self):
        claw_solenoid.set(not self.claw_toggled)

    def tank_to_movement(self):
        turn_difference = abs(self.left_up - self.right_up) / 4
        smoothed_left = self.left_up - turn_difference if self.left_up > self.right_up else self.left_up + turn_difference
        smoothed_right = self.right_up + turn_difference if self.left_up > self.right_up else self.right_up - turn_difference
        if self.crawl == False:
            set_drive_power(smoothed_left, smoothed_right)
        else:
            set_drive_power(smoothed_left / 4, smoothed_right / 4)


class Odometry:
    def __init__(self):
        self.x = 0
        self.y = 0
        self.heading = 0
        self.reset()

    def reset(self):
        self.x = 0
        self.y = 0
        self.heading = inertial_8.heading(DEGREES)
        self.left_position = left_side_motor_a.position(DEGREES)
        self.right_position = right_side_motor_a.position(DEGREES)

    def angle_error(self, target, current):
        return (target - current + 180) % 360 - 180

    def update(self):
        left_position = left_side_motor_a.position(DEGREES)
        right_position = right_side_motor_a.position(DEGREES)
        left_delta = (left_position - self.left_position) * ODOMETRY_INCHES_PER_DEGREE
        right_delta = (right_position - self.right_position) * ODOMETRY_INCHES_PER_DEGREE
        self.left_position = left_position
        self.right_position = right_position

        new_heading = inertial_8.heading(DEGREES)
        heading_delta = self.angle_error(new_heading, self.heading)
        average_distance = (left_delta + right_delta) / 2.0
        midpoint_heading = self.heading + heading_delta / 2.0
        heading_radians = math.radians(midpoint_heading)
        self.x += average_distance * math.cos(heading_radians)
        self.y += average_distance * math.sin(heading_radians)
        self.heading = new_heading


class PID:
    def __init__(self, proportional, integral, derivative, minimum, maximum):
        self.proportional = proportional
        self.integral = integral
        self.derivative = derivative
        self.minimum = minimum
        self.maximum = maximum
        self.reset()

    def reset(self):
        self.previous_error = 0.0
        self.total_error = 0.0

    def update(self, error):
        self.total_error += error
        derivative = error - self.previous_error
        self.previous_error = error
        output = (self.proportional * error + self.integral * self.total_error + self.derivative * derivative
        )
        return clamp(output, self.minimum, self.maximum)


class Autonomous:
    def __init__(self):
        self.odometry = Odometry()
        self.current_step = 0
        self.heading_pid = PID(0.8, 0.0, 0.05, -40, 40)
        self.distance_pid = PID(0.8, 0.0, 0.0, 8, 50)

    def start(self):
        try:
            inertial_8.set_heading(0)
            self.odometry.reset()
            self.current_step = 0
            self.heading_pid.reset()
            self.distance_pid.reset()
        except:
            pass

    def update(self):
        try:
            self.odometry.update()
            if self.current_step >= len(list_of_steps):
                set_drive_power(0, 0)
                return

            step = list_of_steps[self.current_step]
            delta_x = step["x"] - self.odometry.x
            delta_y = step["y"] - self.odometry.y
            distance = math.sqrt(delta_x * delta_x + delta_y * delta_y)
            if distance <= step["distance_margin"]:
                self.current_step += 1
                self.heading_pid.reset()
                self.distance_pid.reset()
                set_drive_power(0, 0)
                return

            target_heading = math.degrees(math.atan2(delta_y, delta_x)) % 360
            # Reverse steps: keep the front pointing the same way and
            # back up to the point instead of turning around.
            reverse = step.get("reverse", False)
            if reverse:
                target_heading = (target_heading + 180) % 360
            heading_error = self.odometry.angle_error(target_heading, self.odometry.heading)
            turn = 0
            if abs(heading_error) > step["rotation_margin"]:
                turn = self.heading_pid.update(heading_error)
            if abs(heading_error) > 30:
                set_drive_power(turn, -turn)
            else:
                forward = self.distance_pid.update(distance)
                if reverse:
                    forward = -forward
                set_drive_power(forward + turn, forward - turn)
        except:
            pass

def calibrate_inertial():
    inertial_8.calibrate()
    while inertial_8.is_calibrating():
        wait(50, MSEC)
    inertial_8.set_heading(0)


calibrate_inertial()
main_d = Drivetrain()
main_a = Autonomous()


def autonomous():
    main_a.start()
    timer = 0
    while True:
        timer += 1
        if timer <= 10:
            set_drive_power(100,100)
        elif timer <= 40:
            set_drive_power(-100,-100)
        elif timer <= 60:
            set_drive_power(100,100)
        elif timer <= 90:
            set_drive_power(-100,-100)
        elif timer <= 110:
            set_drive_power(100,100)
        else:
            right_side.stop()
            left_side.stop()
        wait(20, MSEC)

    '''
    while True:
        main_a.update()
        wait(20, MSEC)
    '''


def user_control():
    brain.screen.print("driver control")
    main_a.odometry.reset()
    while True:
        main_d.get_controls()
        main_d.tank_to_movement()
        main_a.odometry.update()
        main_d.pulley()
        main_d.claw()
        wait(20, MSEC)


competition = Competition(user_control, autonomous)
print("bruh",5)
