# Author: Do Hong Son
import pybullet as p
import pybullet_data
import numpy as np

def main():
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    robot_id = p.loadURDF("src/simulation/urdf/fred_with_spheres_new.urdf", 
                          basePosition=[0, 0, 0], 
                          useFixedBase=True,
                          flags=p.URDF_USE_INERTIA_FROM_FILE)
                          
    num_joints = p.getNumJoints(robot_id)
    
    active_joints = []
    joint_names = []
    for i in range(num_joints):
        info = p.getJointInfo(robot_id, i)
        joint_type = info[2]
        if joint_type != p.JOINT_FIXED:
            active_joints.append(i)
            joint_names.append(info[1].decode('utf-8'))
            
    target_angles = {
        'base_to_base_plate': 0.000,
        'base_plate_to_arm_lower': 0.000,
        'arm_lower_to_arm_upper': 1.554,
        'arm_upper_to_wrist': 1.687,
        'wrist_to_wrist_servo': 0.000,
        'wrist_servo_to_gripper': -0.066,
        'wrist_sphere3': 0.000,
        'wrist_servo_to_sphere2': 0.000,
        'wrist_to_sphere1': 0.000
    }
    
    q_custom = [0.0] * len(active_joints)
    for i, name in enumerate(joint_names):
        if name in target_angles:
            q_custom[i] = target_angles[name]
            
    v_zero = [0.0] * len(active_joints)
    a_zero = [0.0] * len(active_joints)
    
    torques = p.calculateInverseDynamics(robot_id, q_custom, v_zero, a_zero)
    
    print("=== CUSTOM POSE TORQUE ===")
    print("Unit: Newton-meters (N.m)")
    for i, name in enumerate(joint_names):
        t = torques[i]
        kgcm = t * 10.197
        print(f"Joint {name}: {t:.4f} N.m ({kgcm:.2f} kg.cm)")

    p.disconnect()

if __name__ == '__main__':
    main()
