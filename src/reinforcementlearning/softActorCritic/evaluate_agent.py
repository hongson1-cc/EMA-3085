# Author: Do Hong Son
import inspect
import os
import sys
from time import sleep

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..')))

import tensorflow as tf
from src.reinforcementlearning.environment.robot_env_with_obstacles import RobotEnvWithObstacles
from src.reinforcementlearning.environment.scenario import sensible_scenarios, test
from src.reinforcementlearning.softActorCritic.sac_utils import create_agent,    initialize_and_restore_train_checkpointer
from tf_agents.environments import tf_py_environment

def main():
    checkpoint_dir = 'rs_01_grid_new_network'
    robot_env_no_obstacles = False

    current_dir = os.path.dirname(os.path.abspath(inspect.getfile(inspect.currentframe())))
    root_dir = os.path.expanduser(current_dir + '/checkpoints/' + checkpoint_dir)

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

    import pybullet as p

    for i in range(100):
        reward = 0

        time_step = eval_py_env.reset()
        p.removeAllUserDebugItems(physicsClientId=env._physics_client)
        
        prev_pos = env._current_pose
        prev_xyz = [prev_pos.x/100.0, prev_pos.y/100.0, prev_pos.z/100.0]

        while not time_step.is_last():
            action_step = tf_agent.policy.action(time_step)
            time_step = eval_py_env.step(action_step.action)
            reward += time_step.reward
            
            curr_pos = env._current_pose
            curr_xyz = [curr_pos.x/100.0, curr_pos.y/100.0, curr_pos.z/100.0]
            p.addUserDebugLine(prev_xyz, curr_xyz, [1, 0, 1], 3, physicsClientId=env._physics_client)
            prev_xyz = curr_xyz
            
            sleep(0.05)
        print("reward for episode {} is= {}".format(i, reward))
        sleep(2)

    print("whoop")

if __name__ == '__main__':
    tf.config.experimental_run_functions_eagerly(True)
    with tf.device('/CPU:0'):
        main()
