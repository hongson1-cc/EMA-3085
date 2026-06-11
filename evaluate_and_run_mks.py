# Author: Do Hong Son
import os
import inspect
import tensorflow as tf
import pybullet as p
import numpy as np
import time

from src.reinforcementlearning.environment.robot_env_with_obstacles import RobotEnvWithObstacles
from src.reinforcementlearning.environment.scenario import sensible_scenarios
from src.reinforcementlearning.softActorCritic.soft_actor_critic import create_agent,    initialize_and_restore_train_checkpointer
from tf_agents.environments import tf_py_environment

from src.robot_controllers.mks_robot.mks_robot_controller import MksRobotController

def main():
    
    PORT = '/dev/ttyACM0'  
    print(f"Connecting to MKS Monster8 at {PORT}...")
    try:
        mks_robot = MksRobotController(port=PORT, robot_config=None, perform_safety_checks=False)
        mks_robot.enable_servos()
        print("Hardware connected successfully!")
    except Exception as e:
        print("Failed to connect to MKS board. Running virtual simulation only.")
        mks_robot = None
    
    checkpoint_dir = 'rs_01_grid_new_network'
    robot_env_no_obstacles = False

    current_dir = os.path.dirname(os.path.abspath(inspect.getfile(inspect.currentframe())))
    root_dir = os.path.expanduser(current_dir + '/src/reinforcementlearning/softActorCritic/checkpoints/' + checkpoint_dir)
    train_dir = os.path.join(root_dir, 'train')
    
    tf.compat.v1.enable_v2_behavior()
    global_step = tf.compat.v1.train.create_global_step()

    use_gui = True

    env = RobotEnvWithObstacles(use_gui=use_gui, scenarios=sensible_scenarios, is_eval=True, draw_debug_lines=True)
    env.set_step_size(xyz=3, abg=0.1, steps=500)

    eval_py_env = tf_py_environment.TFPyEnvironment(env)

    with tf.compat.v2.summary.record_if(False):
        tf_agent = create_agent(eval_py_env, None, robot_env_no_obstacles)
        initialize_and_restore_train_checkpointer(train_dir, tf_agent, global_step)

    print("\nStarting Evaluation process...")
    for i in range(100):
        print(f"\n--- STARTING EPISODE {i+1} ---")
        reward = 0
        time_step = eval_py_env.reset()
        p.removeAllUserDebugItems(physicsClientId=env._physics_client)
        
        prev_pos = env._current_pose
        prev_xyz = [prev_pos.x/100.0, prev_pos.y/100.0, prev_pos.z/100.0]

        trajectory_angles = []

        print("1. Running high-speed AI simulation on PyBullet...")
        while not time_step.is_last():
            
            action_step = tf_agent.policy.action(time_step)
            
            time_step = eval_py_env.step(action_step.action)
            reward += time_step.reward
            
            trajectory_angles.append(env._current_angles)
            
            curr_pos = env._current_pose
            curr_xyz = [curr_pos.x/100.0, curr_pos.y/100.0, curr_pos.z/100.0]
            p.addUserDebugLine(prev_xyz, curr_xyz, [1, 0, 1], 3, physicsClientId=env._physics_client)
            prev_xyz = curr_xyz
            
        reward_val = float(np.sum(reward))
        print(f"-> Simulation complete (Reward: {reward_val:.2f}) with {len(trajectory_angles)} steps.")
        
        if mks_robot is not None:
            print("2. Sending commands to physical hardware...")
            
            for angles in trajectory_angles:
                mks_robot.move_servos(angles, speed_deg_per_min=3000)
            
            print("-> Waiting for hardware to complete trajectory...")
            mks_robot.wait_for_idle()
            
            print("3. Scenario finished. Homing hardware...")
            angles_home = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            mks_robot.move_servos(angles_home, speed_deg_per_min=2000)
            
            mks_robot.wait_for_idle()
            print("-> Homing complete! Ready for next Episode.")
            
    if mks_robot is not None:
        mks_robot.disable_servos()
        mks_robot.serial_handler.disconnect()

if __name__ == '__main__':
    main()
