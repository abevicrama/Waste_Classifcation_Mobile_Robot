import cv2
import numpy as np
import time
import threading
from camera_feed import CameraServer
import qr
from map_manager import map_manager
from waste_position import WasteDetector
import base64

# Determine if running on Pi or PC for Arm Control
try:
    import arm_controller as arm
    HAS_ARM = True
except ImportError:
    print("[Main] Arm Controller not found. Mocking arm.")
    HAS_ARM = False

# --- CONFIGURATION & CONSTANTS ---
class Config:
    PORT = 5000
    SSL_CERT = "./ssl.crt"
    SSL_KEY = "./ssl.key"
    PI_IP = "10.66.239.1"
    
    # Pins
    PIN_LIDAR_SERVO = 25
    PIN_ULTRA_TRIG = 23
    PIN_ULTRA_ECHO = 24
    
    # Settings
    LIDAR_MAX_DIST = 4.0
    SAFE_DISTANCE = 0.3
    SHOW_PREVIEW = False

config = Config()

# --- HARDWARE INIT ---
try:
    from gpiozero import Servo, DistanceSensor
    from gpiozero.pins.pigpio import PiGPIOFactory
    print(f"[Hardware] Connecting to Pi at {config.PI_IP}...")
    factory = PiGPIOFactory(host=config.PI_IP)
    IS_HARDWARE_READY = True
    print("[Hardware] Connected!")
    
    if HAS_ARM:
        try:
            arm.setup(pin_factory=factory)
            print("[Arm] Raising arm to clear sensors...")
            
            arm.raise_arm()
        except Exception as e:
            print(f"[Hardware] Arm setup failed: {e}")
except Exception as e:
    print(f"[Hardware] Mock Mode: {e}")

    IS_HARDWARE_READY = False
    factory = None

# --- GLOBAL MODULES ---
# --- GLOBAL MODULES ---
waste_detector = WasteDetector()

# Minimal HTML: Just sends video, receives nothing (except maybe status text if we kept it, but user said "only video input")
# We keep the status text just for basic connectivity feedback on the phone screen.
INDEX_HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>Robot Cam</title>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/socket.io/4.0.1/socket.io.js"></script>
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <style>
        body { background-color: #000; color: #fff; text-align: center; }
        video { width: 100%; max-width: 480px; transform: scaleX(1); }
        #status { color: lime; font-family: monospace; }
    </style>
</head>
<body>
    <div id="status">Ready</div>
    <video id="videoInput" autoplay playsinline muted></video>
    <canvas id="canvasInput" style="display:none;"></canvas>
    <script>
        const socket = io();
        const video = document.getElementById('videoInput');
        const canvas = document.getElementById('canvasInput');
        const ctx = canvas.getContext('2d');
        const statusEl = document.getElementById('status');

        socket.on('connect', () => { statusEl.innerText = "Connected"; startCamera(); });
        socket.on('disconnect', () => { statusEl.innerText = "Disconnected"; });

        function startCamera() {
            navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment' } })
                .then(stream => {
                    video.srcObject = stream;
                    setInterval(sendFrame, 100); // 10 FPS
                })
                .catch(err => {
                    statusEl.innerText = "Cam Error: " + err;
                    alert("Camera Error: " + err);
                });
        }
        function sendFrame() {
            if (!video.videoWidth) return;
            canvas.width = video.videoWidth; canvas.height = video.videoHeight;
            ctx.drawImage(video, 0, 0);
            socket.emit('video_frame', canvas.toDataURL('image/jpeg', 0.5));
        }
    </script>
</body>
</html>
"""

server = CameraServer(port=config.PORT, ssl_cert=config.SSL_CERT, ssl_key=config.SSL_KEY, index_html=INDEX_HTML)

# --- VISUAL PROCESSING ---
hsv_lower = np.array([0, 0, 0])      
hsv_upper = np.array([0, 0, 0])
prev_gray = None
FRAME_WIDTH = 320 

def compute_optical_flow(gray_frame):
    global prev_gray
    motion_status = "Static"
    avg_speed = 0.0
    
    if prev_gray is None:
        prev_gray = gray_frame
        # Return zero flow to prevent unpacking error
        return motion_status, avg_speed, np.zeros((gray_frame.shape[0], gray_frame.shape[1], 2), dtype=np.float32)
    
    # Calculate Optical Flow (Farneback)
    flow = cv2.calcOpticalFlowFarneback(prev_gray, gray_frame, None, 0.5, 3, 15, 3, 5, 1.2, 0)
    
    # Calculate Magnitude
    magnitude, _ = cv2.cartToPolar(flow[..., 0], flow[..., 1])
    avg_speed = np.mean(magnitude)
    
    if avg_speed > 2.0: # STUCK_THRESHOLD
        motion_status = "Moving"
    else:
        motion_status = "Stopped"
        
    prev_gray = gray_frame
    return motion_status, avg_speed, flow

def detect_path_and_flow(frame):
    height, width, _ = frame.shape
    aspect_ratio = width / height
    new_height = int(FRAME_WIDTH / aspect_ratio)
    
    # 1. Resize & Blur
    resized = cv2.resize(frame, (FRAME_WIDTH, new_height))
    blurred = cv2.GaussianBlur(resized, (5, 5), 0)
    
    # 2. Color Thresholding
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    color_mask = cv2.inRange(hsv, hsv_lower, hsv_upper)
    
    # 3. Canny Edge Detection
    gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, 50, 150)
    
    # 4. Fusion
    kernel = np.ones((3, 3), np.uint8)
    dilated_edges = cv2.dilate(edges, kernel, iterations=1)
    combined_mask = cv2.bitwise_or(color_mask, dilated_edges)
    
    # 5. Optical Flow
    motion_status, speed, flow_field = compute_optical_flow(gray)

    # 6. Visualization
    vis_img = cv2.cvtColor(combined_mask, cv2.COLOR_GRAY2BGR)
    
    # Draw Flow Vectors
    step = 16
    h, w = gray.shape
    y, x = np.mgrid[step/2:h:step, step/2:w:step].reshape(2,-1).astype(int)
    fx, fy = flow_field[y,x].T
    lines = np.vstack([x, y, x+fx, y+fy]).T.reshape(-1, 2, 2)
    lines = np.int32(lines + 0.5)
    
    if speed > 0.5:
        cv2.polylines(vis_img, lines, 0, (0, 255, 0))
        
    return combined_mask, vis_img, motion_status, speed

# --- LIDAR LOGIC (OPTIMIZED) ---
class LidarScanner:
    def __init__(self):
        # Angles for 4-point scan (Left to Right)
        self.scan_angles = [-0.6, -0.2, 0.2, 0.6] 
        self.center_angle = 0.0 # Forward
        self.current_angle = None # Track current position
        
        if IS_HARDWARE_READY and factory:
            self.servo = Servo(config.PIN_LIDAR_SERVO, pin_factory=factory,
                               min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)
            self.sensor = DistanceSensor(echo=config.PIN_ULTRA_ECHO, trigger=config.PIN_ULTRA_TRIG,
                                         max_distance=config.LIDAR_MAX_DIST, pin_factory=factory)
            self.servo.value = self.center_angle
            self.current_angle = self.center_angle
        else:
            self.servo = None

    def get_front_distance(self):
        """Quick check of front distance. Optimized to skip sleep if already centered."""
        if self.servo:
            if abs(self.current_angle - self.center_angle) > 0.01:
                self.servo.value = self.center_angle
                self.current_angle = self.center_angle
                time.sleep(0.1) # Wait only if moving
            
            # User requested ~100ms interval for stability? 
            # If we skip sleep, we get data instantly. 
            # The sensor updates in background. This is optimal.
            return self.sensor.distance * 100 # Convert to cm
        return 500.0 # Mock infinite

    def scan_four_angles(self):
        """Blocking scan of 4 angles."""
        distances = []
        if not self.servo:
            return [500, 500, 500, 500] # Mock
        
        for angle in self.scan_angles:
            self.servo.value = angle
            self.current_angle = angle
            time.sleep(0.2) # Wait for move
            d = self.sensor.distance * 100 # cm
            distances.append(d)
        
        # Reset to center
        self.servo.value = self.center_angle
        self.current_angle = self.center_angle
        return distances

lidar = LidarScanner()

# --- HELPER FUNCTIONS ---
def analyze_scan(distances):
    # distances: [Right-ish, ... Left-ish] or vice versa depending on servo wiring.
    # Typically -ve is Right, +ve is Left or vice versa. 
    # Let's assume index 0,1 are Right/Center-Right, 2,3 are Center-Left/Left.
    
    # Simple logic: Go where it is open.
    left_avg = sum(distances[2:]) / 2
    right_avg = sum(distances[:2]) / 2
    
    if left_avg > 20 and left_avg > right_avg: return "LEFT"
    if right_avg > 20: return "RIGHT"
    return "BLOCKED" # Both blocked

# --- MOTOR CONTROLLER ---
try:
    from gpiozero import Motor
    class MotorDriver:
        def __init__(self):
            self.ENA = 12
            self.IN1 = 17
            self.IN2 = 18
            self.ENB = 13
            self.IN3 = 27
            self.IN4 = 22
            
            if IS_HARDWARE_READY and factory:
                self.left_motor = Motor(forward=self.IN1, backward=self.IN2, enable=self.ENA, pin_factory=factory)
                self.right_motor = Motor(forward=self.IN3, backward=self.IN4, enable=self.ENB, pin_factory=factory)
            else:
                self.left_motor = None
                self.right_motor = None
        
        def move_forward(self, speed):
            if self.left_motor:
                self.left_motor.forward(speed)
                self.right_motor.backward(speed)
            else: print(f"MOCK: Forward {speed}")

        def move_backward(self, speed):
            if self.left_motor:
                self.left_motor.backward(speed)
                self.right_motor.forward(speed)
            else: print(f"MOCK: Backward {speed}")
        
        def turn_left(self, speed, bias):
            if self.left_motor:
                self.left_motor.backward(speed * bias)
                self.right_motor.backward(speed)
            else: print(f"MOCK: Left {speed}")

        def turn_right(self, speed, bias):
            if self.left_motor:
                self.left_motor.forward(speed)
                self.right_motor.forward(speed * bias)
            else: print(f"MOCK: Right {speed}")

        def stop(self):
            if self.left_motor:
                self.left_motor.stop()
                self.right_motor.stop()
            else: print("MOCK: Stop")

    base = MotorDriver()

except Exception as e:
    print(f"[Motor] Init Error: {e}")
    base = None

# --- MAIN LOOP CONSTANTS ---
SAFE_FRONT_DIST = 40.0 # cm (Updated as per user request)
BACKWARD_TIME = 1.0 # Seconds to move back 10cm (approx)
TURN_TIME = 0.5

# --- GLOBAL STATE ---
latest_frame = None
frame_lock = threading.Lock()
running = True

@server.on_frame
def process_frame(frame):
    global latest_frame
    with frame_lock:
        latest_frame = frame.copy()

def robot_control_loop():
    global latest_frame, final_decision, decision_start_time
    print("[Thread] Robot Logic Started")
    
    while running:
        # Get Frame safely
        with frame_lock:
            if latest_frame is None:
                time.sleep(0.01)
                continue
            frame = latest_frame.copy()
        
        # 1. Visualization
        if config.SHOW_PREVIEW:
            cv2.imshow("Robot View", frame)
        else:
            cv2.imshow("Robot View", frame)
        
        key = cv2.waitKey(1)
        if key == 27: # ESC
            break
        
        # --- 1. PRIORITY SAFETY CHECK (ULTRASONIC / LIDAR) ---
        # "Check through ultrasonic, then stop and scan by camera"
        try:
             front_dist = lidar.get_front_distance()
        except Exception:
             front_dist = 0.0

        # --- A. OBSTACLE ENCOUNTERED ---
        if front_dist < SAFE_FRONT_DIST:
             # STOP IMMEDIATELY
             base.stop()
             
             # Scan Camera while stopped (to see if it's waste)
             if latest_frame is not None:
                 det_frame = latest_frame.copy()
                 detections = waste_detector.detect(det_frame)
                 qrs = qr.detect_and_decode_qr(det_frame)
                 
                 found_something = False
                 
                 # Handle Waste
                 if detections:
                     found_something = True
                     det = detections[0]
                     cx = (det['xyxy'][0] + det['xyxy'][2]) / 2
                     px = (cx / det['img_width']) * 100
                     
                     # Arm Sequence
                     if HAS_ARM and IS_HARDWARE_READY:
                         try:
                             arm.set_gripper("release")
                             time.sleep(1.0) 
                             arm.rotate_stage_percent(px)
                             time.sleep(1.0)
                             arm.lower_arm()
                             time.sleep(1.0)
                             arm.set_gripper("catch")
                             time.sleep(1.0)
                             arm.raise_arm()
                         except Exception as e: 
                             print(f"[Arm] Error: {e}")
                 
                 # Handle QR
                 elif qrs:
                     found_something = True
                     qr_text = qrs[0].get("data", "")
                     print(f"QR Found: {qr_text} - Adding to map")
                     map_manager.add_node(qr_text, [], det_frame)

                 if found_something:
                     continue # Loop back to check distance again

             # If we are here, it's a real obstacle, not waste.
             # --- RECOVERY ---
             print("[Nav] Blocked ({:.1f}cm). Starting Recovery...".format(front_dist))
             base.move_backward(0.5)
             time.sleep(BACKWARD_TIME)
             base.stop()
             
             distances = lidar.scan_four_angles()
             direction = analyze_scan(distances)
             
             if direction == "LEFT":
                 base.turn_left(0.6, 1.0)
                 time.sleep(TURN_TIME)
             elif direction == "RIGHT":
                 base.turn_right(0.6, 1.0)
                 time.sleep(TURN_TIME)
             else:
                 base.move_backward(0.5)
                 time.sleep(BACKWARD_TIME)
             
             base.stop()
        
        # --- B. PATH CLEAR ---
        else:
             # Path is clear (> 40cm). 
             # Check for Waste/QR mid-stride (or stop to catch if found).
             if latest_frame is not None:
                 det_frame = latest_frame.copy()
                 detections = waste_detector.detect(det_frame)
                 qrs = qr.detect_and_decode_qr(det_frame)
                 
                 if detections:
                     # Found Waste -> STOP & Handle
                     base.stop()
                     det = detections[0]
                     cx = (det['xyxy'][0] + det['xyxy'][2]) / 2
                     px = (cx / det['img_width']) * 100
                     
                     if HAS_ARM and IS_HARDWARE_READY:
                         try:
                             arm.set_gripper("release")
                             time.sleep(1.0) 
                             arm.rotate_stage_percent(px)
                             time.sleep(1.0)
                             arm.lower_arm()
                             time.sleep(1.0)
                             arm.set_gripper("catch")
                             time.sleep(1.0)
                             arm.raise_arm()
                         except Exception as e: 
                             print(f"[Arm] Error: {e}")
                     continue

                 elif qrs:
                     # Found QR -> STOP & Handle
                     base.stop()
                     qr_text = qrs[0].get("data", "")
                     print(f"QR Found: {qr_text} - Adding to map")
                     map_manager.add_node(qr_text, [], det_frame)
                     continue
            
             # If nothing found -> KEEP MOVING
             base.move_forward(0.5)

if __name__ == '__main__':
    # Start Robot Thread
    t = threading.Thread(target=robot_control_loop, daemon=True)
    t.start()
    
    try:
        server.run()
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        print("[System] Stopping...")
        if base:
            base.stop()
        print("[System] Shutdown Complete")

