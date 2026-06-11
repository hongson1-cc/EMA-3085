# Author: Do Hong Son
import serial
import time
import threading

class SerialHandler:
    def __init__(self, port='/dev/ttyUSB0', baudrate=115200, timeout=1):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_conn = None
        self.lock = threading.Lock()

    def connect(self):
        try:
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
            time.sleep(2)  
            print(f"Connected to MKS Monster8 on {self.port}")
            return True
        except serial.SerialException as e:
            print(f"Failed to connect to {self.port}: {e}")
            return False

    def disconnect(self):
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
            print("Disconnected from MKS Monster8")

    def send_gcode(self, gcode):
        if not self.serial_conn or not self.serial_conn.is_open:
            print("Serial connection is not open.")
            return False

        with self.lock:
            
            self.serial_conn.reset_input_buffer()
            
            command = gcode.strip() + '\n'
            self.serial_conn.write(command.encode('utf-8'))
            
            response = ""
            start_time = time.time()
            while True:
                if self.serial_conn.in_waiting > 0:
                    line = self.serial_conn.readline().decode('utf-8').strip()
                    response += line + "\n"
                    if line.startswith("ok"):
                        return True
                    elif "error" in line.lower():
                        print(f"Error from MKS: {line}")
                        return False
                
                if time.time() - start_time > self.timeout + 2:
                    print(f"Timeout waiting for response to {gcode}")
                    return False

    def home_all(self):
        """Send G28 command to home all axes"""
        print("Homing all axes...")
        return self.send_gcode("G28")

    def wait_for_idle(self):
        """Send M400 command and block until all motors have completely stopped."""
        original_timeout = self.timeout
        self.timeout = 60  
        res = self.send_gcode("M400")
        self.timeout = original_timeout
        return res
