#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain=Brain()

# Robot configuration code
left_motor_a = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
left_motor_b = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)
left_drive_smart = MotorGroup(left_motor_a, left_motor_b)
right_motor_a = Motor(Ports.PORT3, GearSetting.RATIO_18_1, True)
right_motor_b = Motor(Ports.PORT15, GearSetting.RATIO_18_1, True)
right_drive_smart = MotorGroup(right_motor_a, right_motor_b)
drivetrain_gps = Gps(Ports.PORT1, 0.00, 0.00, MM, 180)
drivetrain = SmartDrive(left_drive_smart, right_drive_smart, drivetrain_gps, 319.19, 320, 40, MM, 1)
controller_1 = Controller(PRIMARY)
# AI Vision Color Descriptions
# AI Vision Code Descriptions
ai_vision_10 = AiVision(Ports.PORT10)


# wait for rotation sensor to fully initialize
wait(30, MSEC)


# Make random actually random
def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))
      
# Set random seed 
initializeRandomSeed()

vexcode_initial_drivetrain_calibration_completed = False
def calibrate_drivetrain():
    # Calibrate the Drivetrain GPS
    global vexcode_initial_drivetrain_calibration_completed
    sleep(200, MSEC)
    brain.screen.print("Calibrating")
    brain.screen.next_row()
    brain.screen.print("GPS")
    drivetrain_gps.calibrate()
    while drivetrain_gps.is_calibrating():
        sleep(25, MSEC)
    vexcode_initial_drivetrain_calibration_completed = True
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)


# Calibrate the Drivetrain
calibrate_drivetrain()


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
drivetrain_l_needs_to_be_stopped_controller_1 = False
drivetrain_r_needs_to_be_stopped_controller_1 = False

# define a task that will handle monitoring inputs from controller_1
def rc_auto_loop_function_controller_1():
    global drivetrain_l_needs_to_be_stopped_controller_1, drivetrain_r_needs_to_be_stopped_controller_1, remote_control_code_enabled
    # process the controller input every 20 milliseconds
    # update the motors based on the input values
    while True:
        if remote_control_code_enabled:
            # stop the motors if the brain is calibrating
            if drivetrain_gps.is_calibrating():
                left_drive_smart.stop()
                right_drive_smart.stop()
                while drivetrain_gps.is_calibrating():
                    sleep(25, MSEC)
            
            # calculate the drivetrain motor velocities from the controller joystick axies
            # left = axis3 + axis1
            # right = axis3 - axis1
            drivetrain_left_side_speed = controller_1.axis3.position() + controller_1.axis1.position()
            drivetrain_right_side_speed = controller_1.axis3.position() - controller_1.axis1.position()
            
            # check if the value is inside of the deadband range
            if drivetrain_left_side_speed < 5 and drivetrain_left_side_speed > -5:
                # check if the left motor has already been stopped
                if drivetrain_l_needs_to_be_stopped_controller_1:
                    # stop the left drive motor
                    left_drive_smart.stop()
                    # tell the code that the left motor has been stopped
                    drivetrain_l_needs_to_be_stopped_controller_1 = False
            else:
                # reset the toggle so that the deadband code knows to stop the left motor next
                # time the input is in the deadband range
                drivetrain_l_needs_to_be_stopped_controller_1 = True
            # check if the value is inside of the deadband range
            if drivetrain_right_side_speed < 5 and drivetrain_right_side_speed > -5:
                # check if the right motor has already been stopped
                if drivetrain_r_needs_to_be_stopped_controller_1:
                    # stop the right drive motor
                    right_drive_smart.stop()
                    # tell the code that the right motor has been stopped
                    drivetrain_r_needs_to_be_stopped_controller_1 = False
            else:
                # reset the toggle so that the deadband code knows to stop the right motor next
                # time the input is in the deadband range
                drivetrain_r_needs_to_be_stopped_controller_1 = True
            
            # only tell the left drive motor to spin if the values are not in the deadband range
            if drivetrain_l_needs_to_be_stopped_controller_1:
                left_drive_smart.set_velocity(drivetrain_left_side_speed, PERCENT)
                left_drive_smart.spin(FORWARD)
            # only tell the right drive motor to spin if the values are not in the deadband range
            if drivetrain_r_needs_to_be_stopped_controller_1:
                right_drive_smart.set_velocity(drivetrain_right_side_speed, PERCENT)
                right_drive_smart.spin(FORWARD)
        # wait before repeating the process
        wait(20, MSEC)

# define variable for remote controller enable/disable
remote_control_code_enabled = True

rc_auto_loop_thread_controller_1 = Thread(rc_auto_loop_function_controller_1)

#endregion VEXcode Generated Robot Configuration

from vex import *

brain = Brain()
controller1 = Controller(PRIMARY)
# ---------------------------------------------------------------------------
# Richard Harris
# 10-31-26
# NOTE - Change ports
# ---------------------------------------------------------------------------
drive_motor = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
steer_motor = Motor(Ports.PORT2, GearSetting.RATIO_36_1, False)

# Motor degrees needed to turn the wheel 1 degree.
STEER_GEAR_RATIO = 1.0

DEADBAND = 10          # percent; ignores joystick drift
STEER_SPEED = 80       # percent; how fast the module rotates to its angle

HORIZONTAL_DIRECTION = REVERSE

# The wheel should point straight ahead (angle 0) when the program starts.
steer_motor.set_position(0, DEGREES)
current_angle = 0


def set_steer_angle(angle):
    global current_angle
    if angle != current_angle:
        steer_motor.spin_to_position(
            angle * STEER_GEAR_RATIO, DEGREES, STEER_SPEED, PERCENT, False
        )
        current_angle = angle


def update_steering():
    vertical = controller1.axis3.position()
    horizontal = controller1.axis4.position()

    # Inside the deadband, keep the last angle.
    if abs(vertical) < DEADBAND and abs(horizontal) < DEADBAND:
        return

    if abs(vertical) >= abs(horizontal):
        set_steer_angle(0)
    else:
        set_steer_angle(90)


def update_drive():
    vertical = controller1.axis2.position()
    horizontal = controller1.axis1.position()

    if abs(vertical) < DEADBAND and abs(horizontal) < DEADBAND:
        drive_motor.stop()
        return

    if abs(vertical) >= abs(horizontal):
        speed = abs(vertical)
        direction = FORWARD if vertical > 0 else REVERSE
    else:
        speed = abs(horizontal)
        direction = HORIZONTAL_DIRECTION

    drive_motor.spin(direction, speed, PERCENT)


# ---------------------------------------------------------------------------
# Main driver-control loop
# ---------------------------------------------------------------------------
while True:
    update_steering()
    update_drive()
    wait(20, MSEC)
