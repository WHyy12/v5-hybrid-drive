# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       Daniel Barrios                                               #
# 	Created:      10/7/2026, 3:26:40 PM                                        #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #


from vex import *
import urandom
import math


class HybridDrive:
    def __init__(self, left_drive_motors: MotorGroup, right_drive_motors: MotorGroup, left_steer_motors: MotorGroup, right_steer_motors: MotorGroup, sensor: Inertial, wheel_travel: vexnumber, track_width: vexnumber, wheel_base: vexnumber, units: vexEnum):
        self.left_drive_motors = left_drive_motors
        self.right_drive_motors = right_drive_motors
        self.left_steer_motors = left_steer_motors
        self.right_steer_motors = right_steer_motors
        self.sensor = sensor
        self.wheel_travel = wheel_travel
        self.track_width = track_width
        self.wheel_base = wheel_base
        self.units = units

    def drive(self, direction, velocity, units) -> None:
        self.left_drive_motors.spin(direction, velocity, units)
        self.right_drive_motors.spin(direction, velocity, units)

    # Note: Units parameter is unused, add unit conversion later
    def drive_for(self, direction, distance, units, velocity, units_v, wait) -> None:
        revolutions = distance / self.wheel_travel

        self.left_drive_motors.spin_for(direction, revolutions, TURNS, velocity, units_v, wait)
        self.right_drive_motors.spin_for(direction, revolutions, TURNS, velocity, units_v, wait)

    def turn(self, direction, velocity, units) -> None:
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE
        
        self.left_steer_motors.spin(direction, velocity, units)
        self.right_steer_motors.spin(direction, velocity, units)

    def turn_for(self, direction, angle, units, velocity, units_v, wait) -> None:
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE
        
        self.left_steer_motors.spin_for(direction, angle, units, velocity, units_v, wait)
        self.right_steer_motors.spin_for(direction, angle, units, velocity, units_v, wait)

    # Note: Units parameter is unused, add unit conversion later
    def turn_to_position(self, rotation, units, velocity, units_v, wait) -> None:
        # Get the angle rotation of the wheels
        left_current_angle = self.left_steer_motors.position() % 360
        right_current_angle = self.right_steer_motors.position() % 360

        # Calculate raw difference to target
        left_error = rotation - left_current_angle
        right_error = rotation - right_current_angle

        left_error = (left_error + 180) % 360 - 180
        right_error = (right_error  + 180) % 360 - 180

        self.left_steer_motors.spin_to_position(self.left_steer_motors.position() + left_error, velocity, units_v, wait)
        self.right_steer_motors.spin_to_position(self.right_steer_motors.position() + right_error, velocity, units_v, wait)

    # NOTE: Using skid steering instead of ackerman steering for now, implement ackerman steering (or different form of steering) later if possible.
    def turn_heading(self, direction, velocity, units) -> None:
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE

        # Lock steering motors to straight ahead to set up skid steering
        self.left_steer_motors.spin_to_position(0, DEGREES, 100, PERCENT, False)
        self.right_steer_motors.spin_to_position(0, DEGREES, 100, PERCENT, False)

        self.left_drive_motors.spin(direction, velocity, units)
        self.right_drive_motors.spin(REVERSE if direction == FORWARD else FORWARD, velocity, units)

    #TODO: Implement turn_heading_for and turn_heading_to_position using skid steering (Will probably need to use a sensor to measure the heading of the robot)
    def turn_heading_for(self, direction, angle, units, velocity, units_v, wait) -> None:
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE

        self.starting_heading = self.sensor.heading(DEGREES)

        self.target_heading = (self.starting_heading + angle) % 360

        tolerence = 1.5

        # TODO: Add turning logic

    def turn_heading_to_position(self, rotation, units, velocity, units_v, wait) -> None:
        ...

    def stop(self) -> None:
        self.left_drive_motors.stop()
        self.right_drive_motors.stop()
        self.left_steer_motors.stop()
        self.right_steer_motors.stop()


class Vector2D:
    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y

    def magnitude(self) -> float:
        return math.sqrt(self.x ** 2 + self.y ** 2)

    def normalize(self):
        mag = self.magnitude()
        if mag == 0:
            return Vector2D(0, 0)
        return Vector2D(self.x / mag, self.y / mag)

    def get_angle(self) -> float:
        return math.degrees(math.atan2(self.y, self.x))


brain=Brain()


# TODO: Change port numbers to match actual robot configuration
controller = Controller(PRIMARY)
left_motor_a = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
left_motor_b = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)
right_motor_a = Motor(Ports.PORT4, GearSetting.RATIO_18_1, True)
right_motor_b = Motor(Ports.PORT5, GearSetting.RATIO_18_1, True)
left_steer_motor = Motor(Ports.PORT6, GearSetting.RATIO_18_1, False)
right_steer_motor = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)
left_drive_motors = MotorGroup(left_motor_a, left_motor_b)
right_drive_motors = MotorGroup(right_motor_a, right_motor_b)
left_steer_motors = MotorGroup(left_steer_motor)
right_steer_motors = MotorGroup(right_steer_motor)  
inertial = Inertial(Ports.PORT1)
hybrid_drive = HybridDrive(left_drive_motors, right_drive_motors, left_steer_motors, right_steer_motors, inertial, 219.44, 320, 40, MM)


wait(30, MSEC)


# Make random actually random
def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))
      

# Set random seed 
initializeRandomSeed()


def play_vexcode_sound(sound_name):
    # Helper to make playing sounds from the V5 in VEXcode easier and
    # keeps the code cleaner by making it clear what is happening.
    print("VEXPlaySound:" + sound_name)
    wait(5, MSEC)


def main():
    # Add a small delay to make sure we don't print in the middle of the REPL header
    wait(200, MSEC)
    # Clear the console to make sure we don't have the REPL in the console
    print("\033[2J")

    # Calibrate Drivetrain
    sleep(200, MSEC)
    brain.screen.print("Calibrating")
    brain.screen.next_row()
    brain.screen.print("Inertial")
    inertial.calibrate()
    while inertial.is_calibrating():
        sleep(25, MSEC)
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)

    while True:
        # Get the joystick values
        left_joystick_x = controller.axis3.position()
        left_joystick_y = controller.axis4.position()

        # Create a vector from the left joystick values
        left_joy_stick_vector = Vector2D(left_joystick_x, left_joystick_y)

        # Calculate the magnitude and angle of the joystick vector
        magnitude = left_joy_stick_vector.magnitude()
        angle = left_joy_stick_vector.get_angle()

        # Drive the robot based on the joystick input
        hybrid_drive.drive(FORWARD, magnitude, PERCENT)
        hybrid_drive.turn_to_position(angle, DEGREES, 100, PERCENT, False)


if __name__== "__main__":
    main()