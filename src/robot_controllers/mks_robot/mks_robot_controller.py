# Author: Do Hong Son
import sys
import numpy as np
import threading
from src.kinematics.kinematics import inverse_kinematics, forward_position_kinematics
from src.robot_controllers.abstract_robot_controller import AbstractRobotController
from src.robot_controllers.mks_robot.stepper_configurations import stepper_configs
from src.robot_controllers.mks_robot.serial_handler import SerialHandler
from src.utils.decorators import synchronized_with_lock

class MksRobotController(AbstractRobotController):
    def __init__(self, port, robot_config, perform_safety_checks=True):
        self.robot_config = robot_config
        self.perform_safety_checks = perform_safety_checks
        self.configs = stepper_configs
        
        self.serial_handler = SerialHandler(port=port)
        if not self.serial_handler.connect():
            if self.perform_safety_checks:
                print('Failed to setup the MKS Robot Controller, exiting')
                sys.exit()

        self._current_angles = np.zeros(7, dtype=np.float64)
        self.status = False
        self.lock = threading.RLock()

    def enable_servos(self):
        """Enable power for motors and disable Cold Extrusion."""
        if not self.serial_handler.serial_conn:
            self.serial_handler.connect()
        
        self.serial_handler.send_gcode("M17")
        
        self.serial_handler.send_gcode("M302 P1") 
        self.serial_handler.send_gcode("M302 S0") 
        print("Motors enabled and Cold Extrusion disabled.")

    def disable_servos(self):
        
        self.serial_handler.send_gcode("M84")

    def move_to_pose(self, pose):
        angles = inverse_kinematics(pose, self.robot_config)
        self.move_servos(angles)
        return 0, 0 

    def move_to_pose_and_give_new_angles(self, pose):
        angles = inverse_kinematics(pose, self.robot_config)
        self.move_servos(angles)
        return angles

    def _angles_to_gcode(self, angles, speed_deg_per_min=1000):
        """
        Convert radians to machine units (degrees or steps) based on firmware.
        Assuming the firmware expects degrees on the axes X, Y, Z, A, B, C.
        """
        gcode = "G1 "
        
        for i in range(1, 7):
            axis = self.configs[i].axis_name
            
            degrees = np.degrees(angles[i])
            gcode += f"{axis}{degrees:.2f} "
        
        gcode += f"F{int(speed_deg_per_min)}"
        return gcode

    def move_servos(self, angles, speed_deg_per_min=1000):
        self._current_angles = angles
        gcode_cmd = self._angles_to_gcode(angles, speed_deg_per_min)
        self.serial_handler.send_gcode(gcode_cmd)
        return 0 

    def get_current_angles(self):
        """
        Since steppers don't provide easy real-time positional feedback without encoders,
        we usually return the last commanded angles.
        If using Klipper/Marlin, M114 can be used to query positions.
        """
        return self._current_angles

    def set_gripper(self, new_gripper_state):
        
        pass

    def set_velocity_profile(self): pass
    def set_pid(self): pass
    def set_servo_torque(self, servo_id, enable): pass
    
    @synchronized_with_lock("lock")
    def get_status(self): return self.status

    @synchronized_with_lock("lock")
    def change_status(self, new_state): self.status = new_state

    def set_pid_single_servo(self, servo_id, p, i, d): pass
    def set_servo_position(self, servo_id, pos): pass
    def get_servo_position(self, servo_id): return 0

    def pose_to_angles(self, pose):
        return inverse_kinematics(pose, self.robot_config)

    def reset_to_pose(self, pose):
        angles = self.pose_to_angles(pose)
        self.move_servos(angles)

    def wait_for_idle(self):
        """Force Python to wait until the physical motors finish moving."""
        self.serial_handler.wait_for_idle()
