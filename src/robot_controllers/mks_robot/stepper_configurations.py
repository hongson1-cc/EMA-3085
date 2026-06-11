# Author: Do Hong Son
class StepperConfig:
    def __init__(self, axis_name, steps_per_rev, microstepping, gear_ratio, max_speed):
        self.axis_name = axis_name 
        self.steps_per_rev = steps_per_rev 
        self.microstepping = microstepping 
        self.gear_ratio = gear_ratio 
        self.max_speed = max_speed 

stepper_configs = {
    1: StepperConfig(axis_name="X", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    2: StepperConfig(axis_name="Y", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    3: StepperConfig(axis_name="Z", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    4: StepperConfig(axis_name="E0", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    5: StepperConfig(axis_name="E1", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    6: StepperConfig(axis_name="E2", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=1000), 
    7: StepperConfig(axis_name="E3", steps_per_rev=200, microstepping=16, gear_ratio=1.0, max_speed=500),  
}
