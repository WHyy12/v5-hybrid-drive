#region VEXcode Generated Robot Configuration
from vex import *
import urandom
import math

# Brain should be defined by default
brain=Brain()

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

#endregion VEXcode Generated Robot Configuration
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
