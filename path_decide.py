"""
Robot Path Detection Server with Advanced CV
- Features: Color Thresholding + Canny Edge Detection + Optical Flow.
- Real-time Calibration.
- Movement & Stuck Detection.
"""
import cv2
import numpy as np
import time
from camera_feed import CameraServer
import qr 
from map_manager import map_manager


# --- CONFIGURATION ---
class Config:
    PORT = 5000
    SSL_CERT = "./ssl.crt"
    SSL_KEY = "./ssl.key"
    
    # NETWORK
    PI_IP = "10.66.239.1"
    
    # Lidar / Ultrasonic
    PIN_LIDAR_SERVO = 25
    PIN_ULTRA_TRIG = 23
    PIN_ULTRA_ECHO = 24
    
    # Servo Settings
    SERVO_MIN_PULSE = 0.5/1000
    SERVO_MAX_PULSE = 2.5/1000
    
    
    # Lidar Settings
    LIDAR_MAX_DIST = 4.0 # meters
    SAFE_DISTANCE = 0.3 # 30 cm stop distance
    
    # Debug
    SHOW_PREVIEW = False # Set to False to prevent Server Window freezing


config = Config()

# --- HARDWARE CHECK ---
try:
    from gpiozero import Servo, DistanceSensor
    from gpiozero.pins.pigpio import PiGPIOFactory
    
    print(f"[Hardware] Attempting to connect to Pi at {config.PI_IP}...")
    factory = PiGPIOFactory(host=config.PI_IP)
    IS_HARDWARE_READY = True
    print("[Hardware] Connected successfully!")
except ImportError:
    print("Warning: gpiozero not found. Running in MOCK mode.")
    IS_HARDWARE_READY = False
    factory = None
except Exception as e:
    print(f"Hardware Error (Connection failed?): {e}. Running in MOCK mode.")
    IS_HARDWARE_READY = False
    factory = None

# Default Thresholds
hsv_lower = np.array([0, 0, 0])      
hsv_upper = np.array([0, 0, 0])

# Canny Settings
CANNY_THRES1 = 50
CANNY_THRES2 = 150

# ROI Settings
ROI_TOP_RATIO = 0.5 
ROI_BOTTOM_RATIO = 1.0

# Steering Logic
CENTER_TOLERANCE = 20
MIN_CONTOUR_AREA = 500
FRAME_WIDTH = 320 

# Optical Flow Global State
prev_gray = None
STUCK_THRESHOLD = 2.0 # Minimum raw pixel movement to be considered "moving"

# HTML Template (Same as before)
INDEX_HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>Robot Vision Control</title>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/socket.io/4.0.1/socket.io.js"></script>
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <style>
        body { background-color: #222; color: white; text-align: center; font-family: sans-serif; }
        .container { display: flex; flex-direction: column; align-items: center; }
        .video-container { display: flex; gap: 10px; justify-content: center; flex-wrap: wrap; }
        video, canvas { width: 45%; max-width: 320px; border: 2px solid #444; }
        .controls { width: 90%; max-width: 600px; margin-top: 20px; text-align: left; background: #333; padding: 10px; border-radius: 8px;}
        .slider-group { margin-bottom: 10px; }
        label { display: inline-block; width: 100px; }
        input[type=range] { width: calc(100% - 150px); }
        #command { font-size: 2em; color: yellow; margin: 10px 0; font-weight: bold;}
        #motion { font-size: 1.2em; color: cyan; margin-bottom: 10px; }
    </style>
</head>
<body>
    <h1>Robot Vision Control</h1>
    <div id="command">WAITING...</div>
    <div id="motion">Motion: Unknown</div>
    
    <div class="video-container">
        <div>
            <p>Camera</p>
            <video id="videoInput" autoplay playsinline muted></video>
        </div>
    </div>
    
    <canvas id="canvasInput" style="display:none;"></canvas>

    <div class="container">
        <div class="controls">
            <h3>HSV Thresholds (Color)</h3>
            <div class="slider-group">
                <label>H Min: <span id="val_h_min">0</span></label>
                <input type="range" id="h_min" min="0" max="180" value="0" oninput="updateHSV()">
            </div>
            <div class="slider-group">
                <label>H Max: <span id="val_h_max">180</span></label>
                <input type="range" id="h_max" min="0" max="180" value="0" oninput="updateHSV()">
            </div>
            <div class="slider-group">
                <label>S Min: <span id="val_s_min">0</span></label>
                <input type="range" id="s_min" min="0" max="255" value="0" oninput="updateHSV()">
            </div>
            <div class="slider-group">
                <label>S Max: <span id="val_s_max">255</span></label>
                <input type="range" id="s_max" min="0" max="255" value="255" oninput="updateHSV()">
            </div>
            <div class="slider-group">
                <label>V Min: <span id="val_v_min">0</span></label>
                <input type="range" id="v_min" min="0" max="255" value="0" oninput="updateHSV()">
            </div>
            <div class="slider-group">
                <label>V Max: <span id="val_v_max">255</span></label>
                <input type="range" id="v_max" min="0" max="255" value="255" oninput="updateHSV()">
            </div>
        </div>
    </div>

    <script>
        const socket = io();
        const video = document.getElementById('videoInput');
        const canvasInput = document.getElementById('canvasInput');
        const contextInput = canvasInput.getContext('2d');
        const commandDisplay = document.getElementById('command');
        const motionDisplay = document.getElementById('motion');

        socket.on('connect', () => {
             console.log("Connected");
             startCamera();
        });

        socket.on('disconnect', () => {
            console.log("Disconnected");
            const cmd = document.getElementById('command');
            cmd.innerText = "Disconnected! Reconnecting...";
            cmd.style.color = "red";
            setTimeout(checkServer, 1000);
        });

        function checkServer() {
            fetch(window.location.href, { method: 'HEAD' })
                .then(res => {
                    if (res.ok) {
                        window.location.reload();
                    } else {
                        setTimeout(checkServer, 1000);
                    }
                })
                .catch(err => {
                    setTimeout(checkServer, 1000);
                });
        }


        socket.on('steering_update', (data) => {
            commandDisplay.innerText = data.command;
            motionDisplay.innerText = "Motion: " + data.motion;
            
            if (data.motion === "STUCK!") {
                motionDisplay.style.color = "red";
            } else {
                motionDisplay.style.color = "cyan";
            }
        });

        function startCamera() {
            navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment', width: { ideal: 640 }, height: { ideal: 480 } } })
                .then(stream => {
                    video.srcObject = stream;
                    setInterval(sendFrame, 100); 
                })
                .catch(err => {
                    alert("Error: " + err);
                });
        }

        function sendFrame() {
            if (!video.videoWidth) return;
            canvasInput.width = video.videoWidth;
            canvasInput.height = video.videoHeight;
            contextInput.drawImage(video, 0, 0, canvasInput.width, canvasInput.height);
            const data = canvasInput.toDataURL('image/jpeg', 0.5); 
            socket.emit('video_frame', data);
        }

        function updateHSV() {
            const h_min = parseInt(document.getElementById('h_min').value);
            const h_max = parseInt(document.getElementById('h_max').value);
            const s_min = parseInt(document.getElementById('s_min').value);
            const s_max = parseInt(document.getElementById('s_max').value);
            const v_min = parseInt(document.getElementById('v_min').value);
            const v_max = parseInt(document.getElementById('v_max').value);

            document.getElementById('val_h_min').innerText = h_min;
            document.getElementById('val_h_max').innerText = h_max;
            document.getElementById('val_s_min').innerText = s_min;
            document.getElementById('val_s_max').innerText = s_max;
            document.getElementById('val_v_min').innerText = v_min;
            document.getElementById('val_v_max').innerText = v_max;

            socket.emit('update_hsv', {
                lower: [h_min, s_min, v_min],
                upper: [h_max, s_max, v_max]
            });
        }
    </script>
</body>
</html>
"""

# Initialize Server
server = CameraServer(port=config.PORT, ssl_cert=config.SSL_CERT, ssl_key=config.SSL_KEY, index_html=INDEX_HTML)

# Handle Custom Events
@server.socketio.on('update_hsv')
def handle_hsv_update(data):
    global hsv_lower, hsv_upper
    hsv_lower = np.array(data['lower'])
    hsv_upper = np.array(data['upper'])
    print(f"Update -> Lower: {hsv_lower}, Upper: {hsv_upper}")


# --- LIDAR CLASS ---
class LidarScanner:
    def __init__(self):
        self.servo_val = -0.65 # Start at ~30 deg
        self.scan_dir = 0.1 # Step size per tick
        
        # Range 30deg to 150deg mapped to -1..1
        self.min_val = -0.65
        self.max_val = 0.65
        
        self.state = "IDLE"  # IDLE, FORWARD, BACKWARD, DONE
        self.scan_data = []  # List of (angle, distance)
        
        if IS_HARDWARE_READY and factory:
            self.servo = Servo(config.PIN_LIDAR_SERVO, pin_factory=factory,
                               min_pulse_width=config.SERVO_MIN_PULSE, max_pulse_width=config.SERVO_MAX_PULSE)
            self.sensor = DistanceSensor(echo=config.PIN_ULTRA_ECHO, trigger=config.PIN_ULTRA_TRIG,
                                         max_distance=config.LIDAR_MAX_DIST, pin_factory=factory)
            print("Lidar Initialized")
            # Set initial position
            self.servo.value = self.servo_val
        else:
            print("[Lidar] Mock Initialized")
            self.servo = None

    def start_scan(self):
        """Reset and start a fresh scan."""
        self.state = "FORWARD"
        self.scan_data = []
        self.servo_val = self.min_val
        self.scan_dir = 0.1
        if self.servo:
            self.servo.value = self.servo_val
        print("[Lidar] Starting Scan (30 -> 150 -> 30)")

    def tick(self) -> tuple:
        """
        Move servo step-by-step and return metadata.
        Returns: (state, current_distance_or_None, scan_data_snapshot)
        """
        if self.state == "DONE" or self.state == "IDLE":
            return self.state, None, self.scan_data

        dist = 9.99
        
        # 1. Read Distance
        if self.servo:
            dist = self.sensor.distance
        else:
            dist = 2.5 # Mock clear
            
        # Record Data
        # Map servo val back to approximate degrees for easier logic
        # -0.65 -> 30, 0.65 -> 150.  Range = 1.3. Deg Range = 120.
        # deg = (val - min) / (max - min) * 120 + 30
        deg_est = (self.servo_val - self.min_val) / (self.max_val - self.min_val) * 120 + 30
        self.scan_data.append((deg_est, dist))

        # 2. Move Servo
        self.servo_val += self.scan_dir
        
        # State Transitions
        if self.state == "FORWARD":
            if self.servo_val >= self.max_val:
                self.servo_val = self.max_val
                self.scan_dir = -0.1 # Reverse direction
                self.state = "BACKWARD"
        
        elif self.state == "BACKWARD":
            if self.servo_val <= self.min_val:
                self.servo_val = self.min_val
                self.state = "DONE"
                print(f"[Lidar] Scan Complete. Collected {len(self.scan_data)} points.")
        
        # Apply Servo Move
        if self.servo:
            self.servo.value = self.servo_val
            
        return self.state, dist, self.scan_data

lidar = LidarScanner()


def compute_optical_flow(gray_frame):
    global prev_gray
    motion_status = "Static"
    avg_speed = 0.0
    
    if prev_gray is None:
        prev_gray = gray_frame
        return motion_status, avg_speed, gray_frame
    
    # Calculate Optical Flow (Farneback)
    flow = cv2.calcOpticalFlowFarneback(prev_gray, gray_frame, None, 0.5, 3, 15, 3, 5, 1.2, 0)
    
    # Calculate Magnitude and Angle
    magnitude, _ = cv2.cartToPolar(flow[..., 0], flow[..., 1])
    avg_speed = np.mean(magnitude)
    
    if avg_speed > STUCK_THRESHOLD:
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
    edges = cv2.Canny(gray, CANNY_THRES1, CANNY_THRES2)
    
    # 4. Fusion (Combine Color Mask + Edges)
    # Dilate edges slightly to make them connect better with color regions
    kernel = np.ones((3, 3), np.uint8)
    dilated_edges = cv2.dilate(edges, kernel, iterations=1)
    
    combined_mask = cv2.bitwise_or(color_mask, dilated_edges)
    
    # Clean up combined mask
    combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
    combined_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_CLOSE, kernel)
    
    # 5. Optical Flow
    motion_status, speed, flow_field = compute_optical_flow(gray)

    # 6. Visualization Image (Mask + Flow Vectors)
    # Convert mask to color so we can draw colored flow lines on it
    vis_img = cv2.cvtColor(combined_mask, cv2.COLOR_GRAY2BGR)
    
    # Draw Flow Vectors (Grid)
    step = 16
    h, w = gray.shape
    y, x = np.mgrid[step/2:h:step, step/2:w:step].reshape(2,-1).astype(int)
    fx, fy = flow_field[y,x].T
    lines = np.vstack([x, y, x+fx, y+fy]).T.reshape(-1, 2, 2)
    lines = np.int32(lines + 0.5)
    
    # Draw green lines for motion
    if speed > 0.5:
        cv2.polylines(vis_img, lines, 0, (0, 255, 0))
    
    # ROI Extraction for Steering
    mask_h, mask_w = combined_mask.shape
    start_row = int(mask_h * ROI_TOP_RATIO)
    end_row = int(mask_h * ROI_BOTTOM_RATIO)
    roi_mask = combined_mask[start_row:end_row, 0:mask_w]
    
    return roi_mask, vis_img, motion_status, speed

def calculate_steering(roi_mask, motion_status, speed, distance):
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    
    command = "STOP"
    cx = 0
    final_status = motion_status

    # --- OBSTACLE AVOIDANCE ---
    if distance < config.SAFE_DISTANCE:
        command = "STOP"
        final_status = f"OBSTACLE! ({distance:.2f}m)"
        print(f"Obstacle Detected! {distance:.2f}m")
        return command, final_status
    
    if contours:
        largest_contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest_contour) > MIN_CONTOUR_AREA:
            M = cv2.moments(largest_contour)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                center_x = FRAME_WIDTH // 2
                
                if cx < (center_x - CENTER_TOLERANCE):
                    command = "LEFT"
                elif cx > (center_x + CENTER_TOLERANCE):
                    command = "RIGHT"
                else:
                    command = "FORWARD"

    # --- STUCK LOGIC ---
    # If we are commanding movement, but optical flow says we are Stopped...
    if command in ["FORWARD", "LEFT", "RIGHT"] and motion_status == "Stopped":
         # Maybe we are stuck? Or just started moving?
         # Check speed threshold
         if speed < 0.5:
             final_status = "STUCK!"
             # command = "STOP" # Optional: Force stop if stuck to protect motors? 
             # For now, just warn.

    print(f"Cmd: {command} | Motion: {final_status} ({speed:.2f}) | Dist: {distance:.2f}m")
    
    return command, final_status


# Decision Global
final_decision = None

def analyze_and_decide(scan_data, roi_mask):
    """
    Analyze collected Lidar data and Visual Mask to make a ONE-TIME decision.
    scan_data: List of (angle, distance)
    roi_mask: Binary mask of the path
    """
    
    # 1. Analyze Lidar Data
    # Divide into Left (30-70), Center (70-110), Right (110-150)
    left_dists = [d for a, d in scan_data if 30 <= a < 70]
    center_dists = [d for a, d in scan_data if 70 <= a < 110]
    right_dists = [d for a, d in scan_data if 110 <= a <= 150]
    
    avg_left = np.mean(left_dists) if left_dists else 0
    avg_center = np.mean(center_dists) if center_dists else 0
    avg_right = np.mean(right_dists) if right_dists else 0
    
    print(f"[Analysis] L: {avg_left:.2f}m | C: {avg_center:.2f}m | R: {avg_right:.2f}m")
    
    # 2. Analyze Visual Path (Centroid)
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    visual_suggestion = "UNKNOWN"
    
    if contours:
        largest_contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest_contour) > MIN_CONTOUR_AREA:
            M = cv2.moments(largest_contour)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                center_x = FRAME_WIDTH // 2
                if cx < (center_x - CENTER_TOLERANCE):
                    visual_suggestion = "LEFT"
                elif cx > (center_x + CENTER_TOLERANCE):
                    visual_suggestion = "RIGHT"
                else:
                    visual_suggestion = "FORWARD"
    
    print(f"[Analysis] Visual Suggestion: {visual_suggestion}")
    
    # 3. Combine Logic
    # Priority: Safety (Lidar) > Path (Visual)
    
    # Check for immediate blocks
    is_center_blocked = avg_center < config.SAFE_DISTANCE
    is_left_blocked = avg_left < config.SAFE_DISTANCE
    is_right_blocked = avg_right < config.SAFE_DISTANCE
    
    decision = "STOP"
    reason = "Undecided"
    
    if not is_center_blocked and visual_suggestion == "FORWARD":
        decision = "FORWARD"
        reason = "Path Clear"
    elif not is_left_blocked and visual_suggestion == "LEFT":
        decision = "LEFT"
        reason = "Path Left"
    elif not is_right_blocked and visual_suggestion == "RIGHT":
        decision = "RIGHT"
        reason = "Path Right"
    
    # Fallback if visual match is blocked or unknown
    elif visual_suggestion == "UNKNOWN" or (visual_suggestion == "FORWARD" and is_center_blocked):
        if not is_left_blocked and avg_left > avg_right:
             decision = "LEFT"
             reason = "Create Path (Left Open)"
        elif not is_right_blocked and avg_right > avg_left:
             decision = "RIGHT"
             reason = "Create Path (Right Open)"
        elif not is_center_blocked:
             decision = "FORWARD"
             reason = "Blind Forward"
        else:
             decision = "STOP"
             reason = "All Blocked"
             
    else:
        # If visual wants left but left blocked -> try right or forward
        if visual_suggestion == "LEFT" and is_left_blocked:
             if not is_center_blocked:
                 decision = "FORWARD"
                 reason = "Left Blocked -> Forward"
             elif not is_right_blocked:
                 decision = "RIGHT"
                 reason = "Left Blocked -> Right"
        
        # If visual wants right but right blocked -> try left or forward
        elif visual_suggestion == "RIGHT" and is_right_blocked:
             if not is_center_blocked:
                 decision = "FORWARD"
                 reason = "Right Blocked -> Forward"
             elif not is_left_blocked:
                 decision = "LEFT"
                 reason = "Right Blocked -> Left"

    return decision, reason


frame_count = 0

@server.on_frame
def process_frame(frame):
    global frame_count, final_decision
    
    # Start scan if clean start
    if lidar.state == "IDLE":
        lidar.start_scan()
        
    # Tick Lidar
    state, dist, scan_data = lidar.tick()

    roi_mask, vis_img, motion_status, speed = detect_path_and_flow(frame)
    
    command = "SCANNING..."
    status_msg = f"Scanning... ({len(scan_data)} pts)"
    
    if state == "DONE" and final_decision is None:
        # Scan just finished, make decision
        final_decision, reason = analyze_and_decide(scan_data, roi_mask)
        print(f"!!! DECISION MADE: {final_decision} ({reason}) !!!")
        
        # --- MAPPING LOGIC ---
        # Check for QR Code in the current frame
        qr_text = ""
        try:
            detections = qr.detect_and_decode_qr(frame)
            if detections:
                # Use the first detected QR code
                qr_text = detections[0].get("data", "")
                if qr_text:
                    print(f"[QR] Found: {qr_text}")
        except Exception as e:
            print(f"[QR Error] {e}")

        # Save to Map (Always, to create path history)
        # If qr_text is empty, it saves as an anonymous path node
        map_manager.add_node(qr_text, scan_data, frame)
        
        status_msg = f"MAPPED: {qr_text if qr_text else 'Path Node'}"


    
    if final_decision:
        command = final_decision
        status_msg = f"DECIDED: {final_decision}"

    # Calculate steering mainly for visualization during scan, 
    # but the real command sent to client depends on the Phase.
    # We can still show 'immediate' reaction in debug, but override for protocol.
    
    # Send to client
    server.emit('steering_update', {'command': command, 'motion': status_msg})
    
    # Overlay Status
    cv2.putText(vis_img, f"CMD: {command}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
    cv2.putText(vis_img, f"Status: {status_msg}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)

    if dist:
        cv2.putText(vis_img, f"Lidar: {dist:.2f} m", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255) if dist < config.SAFE_DISTANCE else (0, 255, 0), 2)
    
    frame_count += 1
    
    if config.SHOW_PREVIEW:
        cv2.imshow("Server Preview", vis_img)
        cv2.waitKey(1)



if __name__ == '__main__':
    server.run()
