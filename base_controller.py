import time
import pigpio  # This works because you successfully installed it

# --- CONFIGURATION ---
PI_IP_ADDRESS = '10.66.239.1'

# Motor Pins (Your specific configuration)
# LEFT MOTOR
ENA_PIN = 12       
LEFT_IN1_PIN = 17  
LEFT_IN2_PIN = 18  

# RIGHT MOTOR
ENB_PIN = 13       
RIGHT_IN3_PIN = 22 
RIGHT_IN4_PIN = 27 

def clamp(n, minn, maxn):
    return max(min(maxn, n), minn)

class MotorDriver:
    def __init__(self, pi_ip):
        print(f"Connecting to Raspberry Pi at {pi_ip}...")
        self.pi = pigpio.pi(pi_ip)
        
        if not self.pi.connected:
            print(f"ERROR: Could not connect to {pi_ip}")
            print("Make sure you ran 'sudo pigpiod' on the Raspberry Pi terminal!")
            exit()
        
        print("Connected successfully!")
        self._setup_pins()

    def _setup_pins(self):
        # Define all pins
        self.AIN1, self.AIN2, self.PWMA = LEFT_IN1_PIN, LEFT_IN2_PIN, ENA_PIN
        self.BIN1, self.BIN2, self.PWMB = RIGHT_IN3_PIN, RIGHT_IN4_PIN, ENB_PIN
        
        all_pins = [self.AIN1, self.AIN2, self.PWMA, self.BIN1, self.BIN2, self.PWMB]
        
        # Initialize pins as OUTPUT and set Low
        for p in all_pins:
            self.pi.set_mode(p, pigpio.OUTPUT)
            self.pi.write(p, 0)

        # Setup PWM (Frequency = 1000Hz)
        self.pi.set_PWM_frequency(self.PWMA, 1000)
        self.pi.set_PWM_frequency(self.PWMB, 1000)
        self.pi.set_PWM_dutycycle(self.PWMA, 0)
        self.pi.set_PWM_dutycycle(self.PWMB, 0)

    def set_motors(self, left_speed, right_speed):
        """
        Speed range: -1.0 to 1.0
        """
        # --- LEFT MOTOR ---
        duty_l = int(abs(left_speed) * 255)
        duty_l = clamp(duty_l, 0, 255)
        fwd_l = left_speed >= 0
        self.pi.write(self.AIN1, 1 if fwd_l else 0)
        self.pi.write(self.AIN2, 0 if fwd_l else 1)
        self.pi.set_PWM_dutycycle(self.PWMA, duty_l)

        # --- RIGHT MOTOR ---
        duty_r = int(abs(right_speed) * 255)
        duty_r = clamp(duty_r, 0, 255)
        fwd_r = right_speed >= 0
        self.pi.write(self.BIN1, 1 if fwd_r else 0)
        self.pi.write(self.BIN2, 0 if fwd_r else 1)
        self.pi.set_PWM_dutycycle(self.PWMB, duty_r)

    def stop(self):
        print("Stopping motors...")
        self.set_motors(0, 0)

    def cleanup(self):
        self.stop()
        self.pi.stop() # Disconnect cleanly

# --- MAIN TEST SEQUENCE ---
if __name__ == "__main__":
    bot = MotorDriver(PI_IP_ADDRESS)
    
    try:
        print("\n--- TEST START ---")
        
        print("1. Moving FORWARD (50% speed) for 2 seconds...")
        bot.set_motors(0.35, 0.35)
        time.sleep(2)
        
        print("2. STOPPING for 1 second...")
        bot.stop()
        time.sleep(1)
        
        print("3. Moving BACKWARD (50% speed) for 2 seconds...")
        bot.set_motors(-0.35, -0.35)
        time.sleep(2)

        print("4. Turning LEFT (Left back, Right fwd) for 1 second...")
        bot.set_motors(-0.35, 0.35)
        time.sleep(1)

        print("--- TEST COMPLETE ---")
        
    except KeyboardInterrupt:
        print("\nInterrupted by user!")
    finally:
        bot.cleanup()