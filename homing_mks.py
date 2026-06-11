# Author: Do Hong Son
import time
import numpy as np
from src.robot_controllers.mks_robot.mks_robot_controller import MksRobotController

def main():
    PORT = '/dev/ttyACM0'  
    print(f"Connecting to MKS Monster8 board at {PORT}...")
    
    try:
        mks_robot = MksRobotController(port=PORT, robot_config=None, perform_safety_checks=False)
        mks_robot.enable_servos()
        print("Connection successful! Motors energized.")
    except Exception as e:
        print(f"Failed to connect to MKS board. Error: {e}")
        return

    print("\nHoming motors to 0 degrees...")
    
    angles_home = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    mks_robot.move_servos(angles_home, speed_deg_per_min=2000)
    
    print("Waiting for motors to move...")
    mks_robot.wait_for_idle()

    print("\nHoming complete! Motors are at 0 degrees.")
    
    mks_robot.serial_handler.disconnect()

if __name__ == '__main__':
    main()
