# Author: Do Hong Son
import time
from src.robot_controllers.mks_robot.serial_handler import SerialHandler

def emergency_stop():
    PORT = '/dev/ttyACM0'
    handler = SerialHandler(port=PORT)
    if handler.connect():
        print("Sending emergency stop command to motors...")
        
        handler.send_gcode("M410")
        time.sleep(0.1)
        
        handler.send_gcode("M84")
        print("ALL MOTORS STOPPED AND POWER CUT!")
        handler.disconnect()
    else:
        print("Failed to connect to stop motors!")

if __name__ == '__main__':
    emergency_stop()
