"""Arm controller module with a reusable API for main.py.

This refactors the previous keyboard-driven script into a module exposing
functions/classes that main.py can import and use to rotate the base
by a percentage, move joints, and control the gripper.
"""

import time
from typing import Optional

try:
    from gpiozero import Servo
    # Factory will be passed in
    IS_PIGPIO_READY = True
except Exception:
    IS_PIGPIO_READY = False

# GPIO BCM pin numbers
PIN_STAGE_ROTATION = 5      
PIN_ARM_FORWARD_BACK = 6    
PIN_ARM_UP_DOWN = 26        
PIN_FINGER_GRIP = 19        

class ArmController:
    """High-level arm controller suitable for programmatic control."""

    def __init__(self, pin_factory=None) -> None:
        if not IS_PIGPIO_READY:
            raise RuntimeError("gpiozero/pigpio not available.")

        # Servo setup 
        self.base_servo = Servo(PIN_STAGE_ROTATION, pin_factory=pin_factory,
                                min_pulse_width=0.50/1000, max_pulse_width=1.39/1000)
        self.shoulder_servo = Servo(PIN_ARM_FORWARD_BACK, pin_factory=pin_factory,
                                    min_pulse_width=1.17/1000, max_pulse_width=2.28/1000)
        self.elbow_servo = Servo(PIN_ARM_UP_DOWN, pin_factory=pin_factory,
                                 min_pulse_width=1.17/1000, max_pulse_width=2.28/1000)
        self.gripper_servo = Servo(PIN_FINGER_GRIP, pin_factory=pin_factory,
                                   min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)

    @staticmethod
    def _clamp(val: float, lo: float = -1.0, hi: float = 1.0) -> float:
        return max(lo, min(hi, val))

    def initialize(self) -> None:
        """Move servos to safe initial positions."""
        self.base_servo.value = 0.0       
        self.shoulder_servo.value = 0.0   
        self.elbow_servo.value = 0.0      
        self.gripper_servo.value = -0.44  
        time.sleep(0.5)

    def raise_arm(self) -> None:
        """Raise arm to clear sensors."""
        # Adjusted for closer/backward position
        # Increased shoulder value to move it further back (0.5 -> 0.8)
        self.elbow_servo.value = 0.8
        self.shoulder_servo.value = -0.5
        
        time.sleep(0.5)

    def lower_arm(self) -> None:
        """Lower arm to catch position."""
        self.elbow_servo.value = -0.5
        self.shoulder_servo.value = 0.5
        time.sleep(0.5)

    def set_gripper(self, state: str) -> None:
        if state == 'catch':
            self.gripper_servo.value = 1.0
        elif state == 'release':
            self.gripper_servo.value = -1.0

    def rotate_stage_percent(self, percent: float) -> float:
        p = max(0.0, min(100.0, float(percent)))
        servo_value = 1.0 - (p / 50.0) # Inverted: 100% -> -1.0, 0% -> 1.0 
        servo_value = self._clamp(servo_value)
        self.base_servo.value = servo_value
        return servo_value

    def cleanup(self) -> None:
        try:
            self.base_servo.detach()
            self.shoulder_servo.detach()
            self.elbow_servo.detach()
            self.gripper_servo.detach()
        except Exception:
            pass

_controller: Optional[ArmController] = None

def setup(pin_factory=None) -> None:
    """Create and initialize the arm controller."""
    global _controller
    if _controller is None:
        _controller = ArmController(pin_factory=pin_factory)
        _controller.initialize()

def raise_arm() -> None:
    if _controller:
        _controller.raise_arm()

def lower_arm() -> None:
    if _controller:
        _controller.lower_arm()

def rotate_stage_percent(percent: float) -> float:
    if _controller:
        return _controller.rotate_stage_percent(percent)
    return 0.0

def set_gripper(state: str) -> None:
    if _controller:
        _controller.set_gripper(state)

def cleanup() -> None:
    global _controller
    if _controller is not None:
        _controller.cleanup()
        _controller = None



# Optional: retain keyboard control when running this file directly
if __name__ == '__main__':
    if not IS_PIGPIO_READY:
        print("pigpio not ready. Run 'sudo pigpiod' and re-execute.")
        raise SystemExit(1)

    setup()
    print("Arm initialized. Rotate base to 75% as a quick demo.")
    applied = rotate_stage_percent(75.0)
    print(f"Applied base servo value: {applied:.2f}")
    time.sleep(1.0)
    cleanup()
