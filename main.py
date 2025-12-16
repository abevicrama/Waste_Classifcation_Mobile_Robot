import cv2
import numpy as np
import time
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
waste_detector = WasteDetector()
# Server HTML is imported from camera_feed usually, but we can pass our own index_html if we want custom UI
# Using default for now or we can reuse INDEX_HTML from path_decide.py if we want the sliders.
# For simplicity, reusing the camera_feed defaults but adding the sliders via JS would require copy-pasting the HTML.
# To keep this clean, I will assume the CameraServer default HTML is sufficient or user receives the 'steering_update' event.
# Actually, the user's HTML in path_decide.py had useful UI. I should probably use that.
# Copying INDEX_HTML from path_decide.py (Condensed)
INDEX_HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>Robot Control Center</title>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/socket.io/4.0.1/socket.io.js"></script>
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <style>
        body { background-color: #111; color: white; text-align: center; font-family: sans-serif; }
        video { width: 90%; max-width: 640px; border: 2px solid #555; }
        #status { font-size: 1.5em; color: cyan; margin: 10px; }
        #location { font-size: 1.2em; color: yellow; }
    </style>
</head>
<body>
    <h1>Robot Control Center</h1>
    <div id="status">Connecting...</div>
    <div id="location">Loc: Unknown</div>
    <video id="videoInput" autoplay playsinline muted></video>
    <canvas id="canvasInput" style="display:none;"></canvas>
    <script>
        const socket = io();
        const video = document.getElementById('videoInput');
        const canvas = document.getElementById('canvasInput');
        const ctx = canvas.getContext('2d');
        const statusEl = document.getElementById('status');
        const locEl = document.getElementById('location');

        socket.on('connect', () => { statusEl.innerText = "System Ready"; startCamera(); });
        socket.on('disconnect', () => { statusEl.innerText = "Disconnected! Reconnecting..."; setTimeout(reload, 1000); });
        
        function reload() {
            fetch(window.location.href, { method: 'HEAD' }).then(r => { if(r.ok) window.location.reload(); else setTimeout(reload, 1000); }).catch(e => setTimeout(reload, 1000));
        }

        socket.on('steering_update', (data) => {
            statusEl.innerText = data.command + " | " + data.motion;
            if(data.location) locEl.innerText = "Loc: " + data.location;
        });

        function startCamera() {
            navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment' } }).then(stream => {
                video.srcObject = stream;
                setInterval(sendFrame, 100);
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

# --- LIDAR LOGIC (COPIED/ADAPTED) ---
class LidarScanner:
    def __init__(self):
        self.servo_val = -0.65
        self.scan_dir = 0.1
        self.min_val = -0.65
        self.max_val = 0.65
        self.state = "IDLE"
        self.scan_data = []
        
        if IS_HARDWARE_READY and factory:
            self.servo = Servo(config.PIN_LIDAR_SERVO, pin_factory=factory,
                               min_pulse_width=0.5/1000, max_pulse_width=2.5/1000)
            self.sensor = DistanceSensor(echo=config.PIN_ULTRA_ECHO, trigger=config.PIN_ULTRA_TRIG,
                                         max_distance=config.LIDAR_MAX_DIST, pin_factory=factory)
            self.servo.value = self.servo_val
        else:
            self.servo = None

    def start_scan(self):
        self.state = "FORWARD"
        self.scan_data = []
        self.servo_val = self.min_val
        self.scan_dir = 0.1
        if self.servo: self.servo.value = self.servo_val

    def tick(self):
        dist = 2.5
        if self.state in ["DONE", "IDLE"]: return self.state, None, self.scan_data
        
        if self.servo: dist = self.sensor.distance
        
        deg_est = (self.servo_val - self.min_val) / (self.max_val - self.min_val) * 120 + 30
        self.scan_data.append((deg_est, dist))
        
        self.servo_val += self.scan_dir
        if self.state == "FORWARD":
            if self.servo_val >= self.max_val:
                self.servo_val = self.max_val
                self.scan_dir = -0.1
                self.state = "BACKWARD"
        elif self.state == "BACKWARD":
            if self.servo_val <= self.min_val:
                self.servo_val = self.min_val
                self.state = "DONE"
        
        if self.servo: self.servo.value = self.servo_val
        return self.state, dist, self.scan_data

# --- VISUAL PROCESSING (From path_decide.py) ---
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
        return motion_status, avg_speed, gray_frame
    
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


lidar = LidarScanner()

# --- HELPER FUNCTIONS ---
def analyze_navigation(scan_data):
    # Same logic as path_decide (Simple Sector Analysis)
    left = [d for a, d in scan_data if 30 <= a < 70]
    center = [d for a, d in scan_data if 70 <= a < 110]
    right = [d for a, d in scan_data if 110 <= a <= 150]
    
    l_avg = np.mean(left) if left else 0
    c_avg = np.mean(center) if center else 0
    r_avg = np.mean(right) if right else 0
    
    if c_avg > config.SAFE_DISTANCE: return "FORWARD", "Path Clear"
    if l_avg > r_avg and l_avg > config.SAFE_DISTANCE: return "LEFT", "Avoidance"
    if r_avg > l_avg and r_avg > config.SAFE_DISTANCE: return "RIGHT", "Avoidance"
    return "STOP", "Blocked"

# --- MOTOR CONTROLLER ---
try:
    from gpiozero import Motor
    
    class MotorDriver:
        def __init__(self):
            # Use pins from base_controller_new but with 'factory'
            self.ENA = 12
            self.IN1 = 17
            self.IN2 = 18
            self.ENB = 13
            self.IN3 = 27
            self.IN4 = 22
            
            if IS_HARDWARE_READY and factory:
                print("[Motor] Initializing with Remote Factory...")
                self.left_motor = Motor(forward=self.IN1, backward=self.IN2, enable=self.ENA, pin_factory=factory)
                self.right_motor = Motor(forward=self.IN3, backward=self.IN4, enable=self.ENB, pin_factory=factory)
            else:
                self.left_motor = None
                self.right_motor = None
        
        def move_forward(self, speed):
            if self.left_motor:
                self.left_motor.forward(speed)
                self.right_motor.backward(speed)
            else:
                print(f"MOCK: Forward {speed}")

        def move_backward(self, speed):
            if self.left_motor:
                self.left_motor.backward(speed)
                self.right_motor.forward(speed)
            else:
                print(f"MOCK: Backward {speed}")
        
        def turn_left(self, speed, bias):
            if self.left_motor:
                self.left_motor.backward(speed * bias)
                self.right_motor.backward(speed)
            else:
                print(f"MOCK: Left {speed}")

        def turn_right(self, speed, bias):
            if self.left_motor:
                self.left_motor.forward(speed)
                self.right_motor.forward(speed * bias)
            else:
                print(f"MOCK: Right {speed}")

        def stop(self):
            if self.left_motor:
                self.left_motor.stop()
                self.right_motor.stop()
            else:
                print("MOCK: Stop")

    base = MotorDriver()

except Exception as e:
    print(f"[Motor] Init Error: {e}. Mocking.")
    class MockBase:
        def move_forward(self, speed): print(f"MOCK: Forward {speed}")
        def move_backward(self, speed): print(f"MOCK: Backward {speed}")
        def turn_left(self, speed, bias): print(f"MOCK: Left {speed}")
        def turn_right(self, speed, bias): print(f"MOCK: Right {speed}")
        def stop(self): print("MOCK: Stop")
    base = MockBase()


# --- MAIN LOOP ---
frame_count = 0
final_decision = None
decision_start_time = 0
MOVE_DURATION = 0.5 # Short bursts for safety
MOVE_SPEED = 0.5
TURN_POWER = 0.5
TURN_BIAS = 1.0

@server.on_frame
def process_frame(frame):
    global frame_count, final_decision, decision_start_time
    
    current_time = time.time()
    
    # 1. Clone clean frame (Used later for dashboard)
    clean_frame = frame.copy()
    
    # 2. Waste Detection (Priority) - Modifies 'frame' with boxes
    detections = waste_detector.detect(frame)
    if detections:
        print(f"[Main] Detections: {len(detections)}")
    if detections:
        # WASTE FOUND! 
        det = detections[0]
        label = f"Waste ({det['conf']:.2f})"
        
        # Calculate Position
        cx = (det['xyxy'][0] + det['xyxy'][2]) / 2
        px = (cx / det['img_width']) * 100
        
        command = "STOP"
        status = f"WASTE FOUND! Arm -> {px:.1f}%"
        location_info = "Waste Found"
        
        # Stop Motors
        base.stop()
        
        # Draw Box
        x1, y1, x2, y2 = map(int, det['xyxy'])
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        
        # Rotate Arm
        # Rotate Arm & Catch Sequence
        if HAS_ARM and IS_HARDWARE_READY:
             try: 
                 arm.rotate_stage_percent(px)
                 time.sleep(1.0)
                 
                 arm.lower_arm()
                 
                 arm.set_gripper("catch")
                 time.sleep(1.0)
                 
                 arm.raise_arm()
             except Exception as e: 
                 print(f"[Arm] Error: {e}")
        
        # Reset Decision State so we don't move blindly after waste handling
        final_decision = None
        lidar.state = "IDLE" 
        
    else:
        # NAVIGATION / SCANNING
        command = "STOP"
        status = "Idle"
        location_info = "Unknown"

        # Check Location
        try:
            qrs = qr.detect_and_decode_qr(frame)
            if qrs:
                qr_text = qrs[0].get("data", "")
                if qr_text:
                    node = map_manager.get_node_by_qr(qr_text)
                    location_info = f"Known: {qr_text}" if node else f"New: {qr_text}"
        except: pass

        # State Machine for Navigation
        if final_decision:
            # We have a decision, execute it for MOVE_DURATION
            if current_time - decision_start_time < MOVE_DURATION:
                command = final_decision
                status = f"Executing {final_decision}"
                
                # EXECUTE MOTOR COMMANDS
                if command == "FORWARD":
                    base.move_forward(MOVE_SPEED)
                elif command == "LEFT":
                    base.turn_left(TURN_POWER, TURN_BIAS)
                elif command == "RIGHT":
                    base.turn_right(TURN_POWER, TURN_BIAS)
                else:
                    base.stop()
            else:
                # Time is up, stop and rescan
                base.stop()
                final_decision = None
                command = "STOP"
                lidar.start_scan()
        else:
            # Scanning Phase - Ensure stopped
            base.stop()
            
            if lidar.state == "IDLE": lidar.start_scan()
            
            l_state, l_dist, scan_data = lidar.tick()
            status = f"Scanning ({len(scan_data)} pts)"
            
            if l_state == "DONE":
                # Map & Decide
                qr_tag = qrs[0].get("data","") if qrs else ""
                map_manager.add_node(qr_tag, scan_data, frame)
                
                final_decision, reason = analyze_navigation(scan_data)
                print(f"Decision: {final_decision} ({reason})")
                
                decision_start_time = time.time()


    # Create Dashboard Data (Always update data, throttle video)
    waste_detected = False
    bin_detected = False 
    if detections: waste_detected = True
    
    server.emit('dashboard_update', {
        'waste_detected': waste_detected,
        'bin_count': 0,
        'bin_detected': bin_detected
    })

    # --- VISUALIZATION THROTTLING (Every 3rd frame) ---
    if frame_count % 3 == 0:
        # Encode Params: JPEG Quality 40
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 40]

        # 1. Raw Video Feed
        try:
            # Resize if too huge (optional, assuming 640x480 input, 320x240 is better for dashboard)
            small_clean = cv2.resize(clean_frame, (320, 240))
            _, buffer = cv2.imencode('.jpg', small_clean, encode_param)
            raw_b64 = base64.b64encode(buffer).decode('utf-8')
            server.emit('raw_video_feed', f"data:image/jpeg;base64,{raw_b64}")
        except Exception: pass

        # 2. HSV/Flow Output
        try:
            _, hsv_img, _, _ = detect_path_and_flow(frame)
            small_hsv = cv2.resize(hsv_img, (320, 240))
            _, h_buffer = cv2.imencode('.jpg', small_hsv, encode_param)
            hsv_b64 = base64.b64encode(h_buffer).decode('utf-8')
            server.emit('hsv_frame', f"data:image/jpeg;base64,{hsv_b64}")
        except Exception as e:
             pass # print(f"Vis Error: {e}")

        # 3. Detection Feed
        try:
            # Frame already has boxes drawn
            small_det = cv2.resize(frame, (320, 240))
            _, buffer = cv2.imencode('.jpg', small_det, encode_param)
            det_b64 = base64.b64encode(buffer).decode('utf-8')
            server.emit('video_feed', f"data:image/jpeg;base64,{det_b64}")
        except Exception: pass

    # Emit Update
    server.emit('steering_update', {
        'command': command, 
        'motion': status,
        'location': location_info
    })
    
    if config.SHOW_PREVIEW:
        cv2.imshow("Main Preview", frame)
        cv2.waitKey(1)


if __name__ == '__main__':
    server.run()
