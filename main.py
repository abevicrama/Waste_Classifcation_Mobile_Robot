import cv2
import time
import threading
import numpy as np

# --- MODULE IMPORTS ---
try:
    import arm_controller as arm
    HAS_ARM = True
except ImportError:
    HAS_ARM = False
    print("[Main] Arm module not found.")

import qr
from waste_position import WasteDetector
from map_manager import map_manager

# --- CONFIGURATION ---
class Config:
    PI_IP = "10.66.239.1"
    PIN_LIDAR_SERVO = 25
    PIN_ULTRA_TRIG = 23
    PIN_ULTRA_ECHO = 24
    SAFE_DIST = 40.0 # cm

config = Config()

# --- HARDWARE INIT ---
IS_HARDWARE_READY = False
try:
    from gpiozero import Servo, DistanceSensor, Motor
    from gpiozero.pins.pigpio import PiGPIOFactory
    
    factory = PiGPIOFactory(host=config.PI_IP)
    IS_HARDWARE_READY = True
    print("[System] Hardware Connected.")
    
    if HAS_ARM:
        arm.setup(pin_factory=factory)
        arm.raise_arm()

except Exception as e:
    print(f"[System] Hardware Init Failed (Mock Mode): {e}")
    factory = None

# --- COMPONENTS ---

# 1. WASTE DETECTOR
waste_detector = WasteDetector()

# 2. LIDAR SCANNER
class LidarScanner:
    def __init__(self):
        self.scan_angles = [-0.6, -0.2, 0.2, 0.6]
        self.center = 0.0
        self.current = None
        
        if IS_HARDWARE_READY and factory:
            self.servo = Servo(config.PIN_LIDAR_SERVO, pin_factory=factory,
                               min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)
            self.sensor = DistanceSensor(echo=config.PIN_ULTRA_ECHO, trigger=config.PIN_ULTRA_TRIG,
                                         max_distance=4.0, pin_factory=factory)
            self.servo.value = self.center
            self.current = self.center
        else:
            self.servo = None

    def get_front_distance(self):
        if self.servo:
            if abs(self.current - self.center) > 0.01:
                self.servo.value = self.center
                self.current = self.center
                time.sleep(0.1)
            return self.sensor.distance * 100
        return 500.0

    def scan_path(self):
        print("[Lidar] Scanning path...")
        dists = []
        if self.servo:
            for a in self.scan_angles:
                self.servo.value = a
                self.current = a
                time.sleep(0.2)
                d = self.sensor.distance * 100
                dists.append(d)
                print(f"Angle {a}: {d:.1f}cm")
            self.servo.value = self.center
            self.current = self.center
        return dists

lidar = LidarScanner()

# 3. MOTOR DRIVER
class MotorDriver:
    def __init__(self):
        self.ENA, self.IN1, self.IN2 = 12, 17, 18
        self.ENB, self.IN3, self.IN4 = 13, 27, 22
        
        if IS_HARDWARE_READY and factory:
            self.l = Motor(forward=self.IN1, backward=self.IN2, enable=self.ENA, pin_factory=factory)
            self.r = Motor(forward=self.IN3, backward=self.IN4, enable=self.ENB, pin_factory=factory)
        else:
            self.l = None

    def move(self, direction, speed=0.5):
        if not self.l: 
            print(f"[Mock] Move {direction}")
            return

        if direction == "up":
            self.l.forward(speed)
            self.r.backward(speed)
        elif direction == "down":
            self.l.backward(speed)
            self.r.forward(speed)
        elif direction == "left":
            self.l.backward(speed)
            self.r.backward(speed)
        elif direction == "right":
            self.l.forward(speed)
            self.r.forward(speed)

    def stop(self):
        if self.l:
            self.l.stop()
            self.r.stop()

base = MotorDriver()

# --- GLOBAL CAM ---
latest_frame = None
frame_lock = threading.Lock()

def video_stream():
    global latest_frame
    cap = cv2.VideoCapture(0) # Use 0 for local webcam/phone if connected via USB/Droidcam
    # If using IP camera, user might need to adjust. Assuming local for now as per "cv2.imshow".
    
    # Try opening specific indices if 0 fails, or URL if provided
    # Standard: 0
    
    while True:
        ret, frame = cap.read()
        if ret:
            with frame_lock:
                latest_frame = frame
        time.sleep(0.01)

# --- SCANNING FUNCTIONS ---

def scan_for_waste(frame):
    if frame is None: return
    print("[Scan] Checking for WASTE...")
    detections = waste_detector.detect(frame)
    if detections:
        det = detections[0]
        x1, y1, x2, y2 = map(int, det['xyxy'])
        cv2.rectangle(frame, (x1,y1), (x2,y2), (0,255,0), 2)
        print(f"[Scan] Waste Found! Conf: {det['conf']:.2f}")
        # Optional: Auto-rotate arm to it?
    else:
        print("[Scan] No waste found.")

def scan_for_qr(frame):
    if frame is None: return
    print("[Scan] Checking for QR...")
    result = qr.detect_and_decode_qr(frame)
    if result:
        text = result[0].get('data','')
        print(f"[Scan] QR Found: {text}")
    else:
        print("[Scan] No QR found.")


# --- MAIN LOOP ---
def main():
    # Start Video Thread
    t = threading.Thread(target=video_stream, daemon=True)
    t.start()
    
    print("=== MANUAL CONTROL READY ===")
    print("Controls:")
    print("  ARROWS : Drive (Up/Down/Left/Right)")
    print("  W/S    : Arm Elbow Up/Down")
    print("  A/D    : Arm Shoulder Fwd/Back")
    print("  Q/E    : Gripper Catch/Release")
    print("  F      : Scan Waste")
    print("  G      : Scan QR")
    print("  ESC    : Exit")
    
    try:
        while True:
            with frame_lock:
                if latest_frame is None:
                    time.sleep(0.1)
                    continue
                frame = latest_frame.copy()

            cv2.imshow("Robot View", frame)
            
            key = cv2.waitKey(50) # Responsive enough
            
            if key == 27: # ESC
                break
            
            # --- OBSTACLE CHECK ---
            dist = 500.0
            try:
                dist = lidar.get_front_distance()
            except: pass
            
            # --- DRIVE CONTROL ---
            # Windows KeyCodes (Arrows often extend)
            # Up: 2490368, Down: 2621440, Left: 2424832, Right: 2555904 (OpenCV specific)
            # OR simple ord check if mapped differently. 
            # Safest for generic: use ord for w/s/a/d and check 0/1 for arrows if special.
            # Using standard defaults:
            
            if key == 2490368 or key == 82: # UP
                if dist < config.SAFE_DIST:
                    print(f"[Safety] Blocked ({dist:.1f}cm)! Stopping & Scanning...")
                    base.stop()
                    lidar.scan_path() # "stop and scan again"
                else:
                    base.move("up")
                    
            elif key == 2621440 or key == 84: # DOWN
                base.move("down")
            elif key == 2424832 or key == 81: # LEFT
                base.move("left")
            elif key == 2555904 or key == 83: # RIGHT
                base.move("right")
                
            # --- ARM CONTROL ---
            elif key == ord('w'): # Arm Raise (Elbow Up)
                if HAS_ARM: arm._controller.adjust_elbow(0.1)
            elif key == ord('s'): # Arm Down (Elbow Down)
                if HAS_ARM: arm._controller.adjust_elbow(-0.1)
            
            elif key == ord('a'): # Arm Forward (Shoulder Fwd)
                if HAS_ARM: arm._controller.adjust_shoulder(0.1)
            elif key == ord('d'): # Arm Backward (Shoulder Back)
                if HAS_ARM: arm._controller.adjust_shoulder(-0.1)
                
            elif key == ord('q'): # Catch
                if HAS_ARM: arm.set_gripper("catch")
            elif key == ord('e'): # Release
                if HAS_ARM: arm.set_gripper("release")
                
            # --- SCANNING ---
            elif key == ord('f'):
                scan_for_waste(frame)
            elif key == ord('g'):
                scan_for_qr(frame)
            
            else:
                # If no drive key, stop base (Deadman switch style)
                # But we have `waitKey` delay. 
                # Better: Stop only if no key was pressed? 
                # Actually, standard `waitKey` loop requires continuous press.
                # If we want "hold to move", we need to stop if key is -1.
                if key == -1:
                    base.stop()

    except KeyboardInterrupt:
        pass
    finally:
        print("Shutdown...")
        base.stop()
        if HAS_ARM: arm.cleanup()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
