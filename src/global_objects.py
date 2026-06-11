# Author: Do Hong Son
import logging
import sys

from src import global_constants

from functools import lru_cache

from src.robot_controllers.combined_robot.combined_robot import CombinedRobot
@lru_cache(maxsize=1)
def get_robot(port):
    from src.simulation.simulation_utils import start_simulated_robot
    simulated_robot = start_simulated_robot(use_gui=True)
    if global_constants.use_simulation:
        from src.simulation.simulation_utils import start_simulated_robot
        return simulated_robot
    else:
        from src.robot_controllers.dynamixel_robot.dynamixel_robot_controller import DynamixelRobotController
        dynamixel_robot = DynamixelRobotController(port, global_constants.dynamixel_robot_config)
        return CombinedRobot(dynamixel_robot, simulated_robot)
        
def get_servo_config(servo_config_path):
    try:
        with open(servo_config_path, 'r') as servo_config_file:
            return servo_config_file.read()
    except FileNotFoundError:
        logging.error("error getting servo config, exiting")
        sys.exit()

