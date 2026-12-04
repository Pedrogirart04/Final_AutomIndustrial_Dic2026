from DobotTCP import Dobot
import time

ROBOT_IP = "192.168.5.1"
PORT = 29999  # Dashboard port

def check(result, label=""):
    """Library calls return (error_code, response, command)."""
    err, rsp, cmd = result
    print(f"[{label or cmd}] err={err} rsp={rsp}")
    return err


robot = Dobot(ip=ROBOT_IP, port=PORT)
robot.Connect()

try:
    # Clear old alarms, then power up the arm
    check(robot.ClearError(), "ClearError")
    check(robot.EnableRobot(), "EnableRobot")
    time.sleep(2)

    # Keep speed low for first tests
    check(robot.SpeedFactor(20), "SpeedFactor")

    # Joint-space move (angles in degrees: J1..J6)
    # check(robot.MovJ("joint={0,0,90,0,90,0}"), "MovJ joint")

    # Cartesian move (x, y, z in mm; rx, ry, rz in degrees)
    check(robot.MovJ("pose={250,0,200,180,0,0}"), "MovJ pose")

    # Linear Cartesian move
    # check(robot.MovL("pose={250,100,200,180,0,0}"), "MovL")
    # check(robot.MovL("pose={250,-100,200,180,0,0}"), "MovL")

    # Digital output example (e.g. suction/gripper)
    # check(robot.DO(1, 1), "DO on")
    # time.sleep(1)
    # check(robot.DO(1, 0), "DO off")

    # Return to a safe pose
    time.sleep(1)
    check(robot.MovJ("joint={0,0,0,0,0,0}"), "Back to start")    

finally:
    robot.DisableRobot()
    robot.Disconnect()