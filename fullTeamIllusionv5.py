# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       Daniel Barrios, Richard Harris                                               #
# 	Created:      11/13/2026, 7:45:30 PM                                        #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #


from vex import *
import urandom
import math


class FourBar:
    def __init__(self, motors: MotorGroup, gear_ratio: vexnumber):
        self.motors = motors
        self.gear_ratio = gear_ratio

    def move(self, direction, velocity, units):
        self.motors.spin(direction, velocity / self.gear_ratio, units)


class HybridDrive:
    def __init__(self, left_drive_motors: MotorGroup, right_drive_motors: MotorGroup, left_steer_motor: Motor, right_steer_motor: Motor, wheel_travel: vexnumber, track_width: vexnumber, wheel_base: vexnumber, units: vexEnum):
        self.left_drive_motors = left_drive_motors
        self.right_drive_motors = right_drive_motors
        self.left_steer_motor = left_steer_motor
        self.right_steer_motor = right_steer_motor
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
        self.left_steer_motor.spin_to_position(0, DEGREES, 100, PERCENT, False)
        self.right_steer_motor.spin_to_position(0, DEGREES, 100, PERCENT, False)

        self.left_drive_motors.spin(direction, velocity, units)
        self.right_drive_motors.spin(REVERSE if direction == FORWARD else FORWARD, velocity, units)
  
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

    def get_direction(self) -> tuple:
        side = None
        facing = None

        if self.get_angle() <= 0 and self.get_angle() >= 180:
            side = RIGHT
        else:
            side = LEFT

        if self.get_angle() <= 270 or self.get_angle() >= 90:
            facing = FORWARD
        else:
            facing = REVERSE
        
        return side, facing


brain=Brain()

# Robot configuration code
controller_1 = Controller(PRIMARY)
four_bar_motor_group_motor_a = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
four_bar_motor_group_motor_b = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
four_bar_motor_group = MotorGroup(four_bar_motor_group_motor_a, four_bar_motor_group_motor_b)


# wait for rotation sensor to fully initialize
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

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")

# Robot configuration code
solenoid = DigitalOut(brain.three_wire_port.a)
controller_1 = Controller(PRIMARY)


# wait for rotation sensor to fully initialize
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

# add a small delay to make sure we don't print in the middle of the REPL header
wait(200, MSEC)
# clear the console to make sure we don't have the REPL in the console
print("\033[2J")


# define variables used for controlling motors based on controller inputs
controller_1_up_down_buttons_control_motors_stopped = True

# define a task that will handle monitoring inputs from controller_1
def rc_auto_loop_function_controller_1():
    global controller_1_up_down_buttons_control_motors_stopped, remote_control_code_enabled
    # process the controller input every 20 milliseconds
    # update the motors based on the input values
    while True:
        if remote_control_code_enabled:
            # check the buttonUp/buttonDown status
            # to control four_bar_motor_group
            if controller_1.buttonUp.pressing():
                four_bar_motor_group.spin(FORWARD)
                controller_1_up_down_buttons_control_motors_stopped = False
            elif controller_1.buttonDown.pressing():
                four_bar_motor_group.spin(REVERSE)
                controller_1_up_down_buttons_control_motors_stopped = False
            elif not controller_1_up_down_buttons_control_motors_stopped:
                four_bar_motor_group.stop()
                # set the toggle so that we don't constantly tell the motor to stop when
                # the buttons are released
                controller_1_up_down_buttons_control_motors_stopped = True
        # wait before repeating the process
        wait(20, MSEC)

# define variable for remote controller enable/disable
remote_control_code_enabled = True

rc_auto_loop_thread_controller_1 = Thread(rc_auto_loop_function_controller_1)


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
hybrid_drive = HybridDrive(left_drive_motors, right_drive_motors, left_steer_motor, right_steer_motor, 219.44, 320, 40, MM)


# Make random actually random
def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))
      

# Set random seed 
initializeRandomSeed()


def check_deadzone(vec: Vector2D):
    return abs(vec.x) < 5 and abs(vec.y) < 5

def drive_and_steer(vec: Vector2D):
    if check_deadzone(vec):
        hybrid_drive.stop()
        return

    hybrid_drive.drive(FORWARD, vec.magnitude() / 3, PERCENT)
    hybrid_drive.turn_to_position(vec.get_angle(), DEGREES, 100, PERCENT, False)

def heading(vec: Vector2D):
    if check_deadzone(vec):
        hybrid_drive.stop()
        return

    side, _ = vec.get_direction()

    hybrid_drive.turn_heading(side, vec.magnitude(), PERCENT)


def main():
    # Add a small delay to make sure we don't print in the middle of the REPL header
    wait(200, MSEC)
    # Clear the console to make sure we don't have the REPL in the console
    print("\033[2J")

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

        drive_and_steer(left_joy_stick_vector)
        heading(right_joy_stick_vector)

        wait(20, MSEC)


if __name__== "__main__":
    main()

#Four Bar
#The motor ports are 1 for the left motor and 2 for the right motor
print("Console Is Working")
while True:
    if controller_1.buttonR1.pressing():
        four_bar_motor_group.spin(FORWARD)
    if controller_1.buttonR2.pressing():
        four_bar_motor_group.spin(REVERSE)

#Solenoids
#L1 errects the cylinder, and L2 retracts it
solenoid.set(False)
brain.screen.print("Start")
while True:
    if controller_1.buttonL1.pressing():
        solenoid.set(True)
        brain.screen.print("true")
    if controller_1.buttonL2.pressing():
        solenoid.set(False)
        brain.screen.print("false")
    if controller_1.buttonB.pressing():
        brain.screen.print("Test Input")