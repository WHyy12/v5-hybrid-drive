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
    def __init__(self, left_drive_motors: MotorGroup, right_drive_motors: MotorGroup, left_steer_motor: Motor, right_steer_motor: Motor, sensor: Inertial, wheel_travel: vexnumber, track_width: vexnumber, wheel_base: vexnumber, units: vexEnum):
        self.left_drive_motors = left_drive_motors
        self.right_drive_motors = right_drive_motors
        self.left_steer_motor = left_steer_motor
        self.right_steer_motor = right_steer_motor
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
        if direction not in (FORWARD, REVERSE):
            raise ValueError("direction must be FORWARD or REVERSE")
        revolutions = distance / self.wheel_travel

        self.left_drive_motors.spin_for(direction, revolutions, TURNS, velocity, units_v, wait)
        self.right_drive_motors.spin_for(direction, revolutions, TURNS, velocity, units_v, wait)

    def turn(self, direction, velocity, units) -> None:
        if direction not in (LEFT, RIGHT):
            raise ValueError("direction must be LEFT or RIGHT")
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE
        
        self.left_steer_motor.spin(direction, velocity, units)
        self.right_steer_motor.spin(direction, velocity, units)

    def turn_for(self, direction, angle, units, velocity, units_v, wait) -> None:
        if direction == LEFT:
            direction = FORWARD
        elif direction == RIGHT:
            direction = REVERSE
        
        self.left_steer_motor.spin_for(direction, angle, units, velocity, units_v, wait)
        self.right_steer_motor.spin_for(direction, angle, units, velocity, units_v, wait)

    # Note: Units parameter is unused, add unit conversion later
    def turn_to_position(self, rotation, units, velocity, units_v, wait) -> None:
        sprocket_ratio = 3

        # Get the angle rotation of the wheels
        left_current_angle = self.left_steer_motor.position() / sprocket_ratio % 360
        right_current_angle = self.right_steer_motor.position() / sprocket_ratio % 360

        # Calculate raw difference to target
        left_error = rotation - left_current_angle
        right_error = rotation - right_current_angle

        left_error = (left_error + 180) % 360 - 180
        right_error = (right_error  + 180) % 360 - 180

        # Proportional control factor - Determines how strongly to correct
        kp = 0.35

        left_voltage = left_error * kp
        right_voltage = right_error * kp

        print(str(self.left_steer_motor.position()) + ", " + str(self.left_steer_motor.position() + left_error * sprocket_ratio))

        if abs(left_error) > 1.5:
            left_voltage = max(min(left_voltage, 12.0), -12.0)  # Clamp voltage to maximum allowed range
            self.left_steer_motor.spin(FORWARD, left_voltage, VOLT)
        else:
            self.left_steer_motor.stop(HOLD)

        if abs(right_error) > 1.5:
            right_voltage = max(min(right_voltage, 12.0), -12.0)
            self.right_steer_motor.spin(FORWARD, right_voltage, VOLT)
        else:
            self.right_steer_motor.stop(HOLD)

    # NOTE: Using skid steering instead of ackerman steering for now, implement ackerman steering (or different form of steering) later if possible.
    def turn_heading(self, direction, velocity, units) -> None:
        if direction not in (LEFT, RIGHT):
            raise ValueError("direction must be LEFT or RIGHT")
        if direction == LEFT:
            direction = REVERSE
        elif direction == RIGHT:
            direction = FORWARD
        else:
            raise ValueError("direction must be LEFT or RIGHT")

        # Lock steering motors to straight ahead to set up skid steering
        #self.left_steer_motor.spin_to_position(0, DEGREES, 100, PERCENT, False)
        #self.right_steer_motor.spin_to_position(0, DEGREES, 100, PERCENT, False)

        self.left_drive_motors.spin(direction, velocity, units)
        self.right_drive_motors.spin(REVERSE if direction == FORWARD else FORWARD, velocity, units)

    def turn_heading_for(self, direction, angle, units, velocity, units_v) -> None:
        if direction not in (LEFT, RIGHT):
            raise ValueError("direction must be LEFT or RIGHT")
        if units == TURNS:
            angle *= 360
        if angle < 0:
            raise ValueError("angle must be non-negative")

        tolerance = 1.5
        timeout_ms = 15000
        started_at = brain.timer.system()
        turned_angle = 0

        try:
            previous_heading = self.sensor.heading(DEGREES)
            while turned_angle < angle - tolerance:
                current_heading = self.sensor.heading(DEGREES)
                heading_delta = (current_heading - previous_heading + 180) % 360 - 180
                previous_heading = current_heading

                if direction == RIGHT:
                    turned_angle += heading_delta
                else:
                    turned_angle -= heading_delta

                if turned_angle >= angle - tolerance:
                    break
                if brain.timer.system() - started_at >= timeout_ms:
                    raise RuntimeError("heading turn timed out")

                remaining_angle = angle - turned_angle
                speed_scale = max(0.15, min(1, remaining_angle / 30))
                self.turn_heading(direction, velocity * speed_scale, units_v)
                Thread.sleep_for(10, MSEC)
        finally:
            self.stop()

    def turn_heading_to_position(self, rotation, units, velocity, units_v) -> None:
        if units == TURNS:
            rotation *= 360
        target_heading = rotation % 360

        tolerance = 1.5
        timeout_ms = 15000
        started_at = brain.timer.system()

        try:
            while True:
                current_heading = self.sensor.heading(DEGREES)
                error = (target_heading - current_heading + 180) % 360 - 180
                if abs(error) < tolerance:
                    break
                if brain.timer.system() - started_at >= timeout_ms:
                    raise RuntimeError("heading turn timed out")

                direction = RIGHT if error > 0 else LEFT
                speed_scale = max(0.15, min(1, abs(error) / 30))
                self.turn_heading(direction, velocity * speed_scale, units_v)
                Thread.sleep_for(10, MSEC)
        finally:
            self.stop()

    def stop(self) -> None:
        self.left_drive_motors.stop(BRAKE)
        self.right_drive_motors.stop(BRAKE)
        self.left_steer_motor.stop(BRAKE)
        self.right_steer_motor.stop(BRAKE)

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
        return math.degrees(math.atan2(self.x, self.y)) % 360


brain=Brain()


# TODO: Change port numbers to match actual robot configuration
controller = Controller(PRIMARY)
left_motor_a = Motor(Ports.PORT10, GearSetting.RATIO_18_1, False)
left_motor_b = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
right_motor_a = Motor(Ports.PORT20, GearSetting.RATIO_18_1, False)
right_motor_b = Motor(Ports.PORT11, GearSetting.RATIO_18_1, False)
left_steer_motor = Motor(Ports.PORT9, GearSetting.RATIO_18_1, True)
right_steer_motor = Motor(Ports.PORT19, GearSetting.RATIO_18_1, True)
left_drive_motors = MotorGroup(left_motor_a, left_motor_b)
right_drive_motors = MotorGroup(right_motor_a, right_motor_b) 
inertial = Inertial(Ports.PORT1)
hybrid_drive = HybridDrive(left_drive_motors, right_drive_motors, left_steer_motor, right_steer_motor, inertial, 219.44, 320, 40, MM)
ai_vision_drive = AiVision(Ports.PORT8)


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
        left_joystick_x = controller.axis4.position()
        left_joystick_y = controller.axis3.position()
        right_joystick_x = controller.axis1.position()
        right_joystick_y = controller.axis2.position()

        # Create a vector from the joystick values
        left_joy_stick_vector = Vector2D(left_joystick_x, left_joystick_y)
        right_joy_stick_vector = Vector2D(right_joystick_x, right_joystick_y)

        # Calculate the magnitude and angle of the joystick vector
        left_magnitude = left_joy_stick_vector.magnitude()
        left_angle = left_joy_stick_vector.get_angle()

        right_magnitude = right_joy_stick_vector.magnitude()
        right_angle = right_joy_stick_vector.get_angle()

        brain.screen.set_cursor(1, 0)
        brain.screen.print("Angle: " + str(left_angle))
        brain.screen.next_row()
        brain.screen.print("Mag: " + str(left_magnitude))
        brain.screen.next_row()
        brain.screen.print("X: " + str(left_joy_stick_vector.x))
        brain.screen.next_row()
        brain.screen.print("Y: " + str(left_joy_stick_vector.y))

        # If joystick is in deadzone, skip
        if abs(left_joy_stick_vector.x) < 5 and abs(left_joy_stick_vector.y) < 5:
            hybrid_drive.stop()
            wait(20, MSEC)
            continue

        # Drive the robot based on the joystick input
        hybrid_drive.drive(FORWARD, left_magnitude / 3, PERCENT)
        hybrid_drive.turn_to_position(left_angle, DEGREES, 100, PERCENT, False)
        hybrid_drive.turn_heading(LEFT if right_angle < 180 else RIGHT, right_magnitude, PERCENT)

        wait(20, MSEC)


if __name__== "__main__":
    main()