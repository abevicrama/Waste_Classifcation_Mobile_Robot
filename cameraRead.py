"""
Robot Path Detection Server with Advanced CV
- Features: Color Thresholding + Canny Edge Detection + Optical Flow.
- Real-time Calibration.
- Movement & Stuck Detection.
"""
import cv2
import numpy as np
import base64
import os
from flask import Flask, render_template_string
from flask_socketio import SocketIO

# --- CONFIGURATION ---
PORT = 5000
SSL_CERT = "./ssl.crt"
SSL_KEY = "./ssl.key"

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
        <div>
            <p>Fusion View (Color+Edge+Flow)</p>
            <img id="maskOutput" src="" style="width:100%; max-width:320px; border:2px solid #444; background: black;"/>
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
        const maskImg = document.getElementById('maskOutput');
        const commandDisplay = document.getElementById('command');
        const motionDisplay = document.getElementById('motion');

        socket.on('connect', () => {
            console.log("Connected");
            startCamera();
        });

        socket.on('steering_update', (data) => {
            commandDisplay.innerText = data.command;
            motionDisplay.innerText = "Motion: " + data.motion;
            
            if (data.motion === "STUCK!") {
                motionDisplay.style.color = "red";
            } else {
                motionDisplay.style.color = "cyan";
            }
        });

        socket.on('mask_update', (data) => {
            maskImg.src = "data:image/jpeg;base64," + data;
        });

        function startCamera() {
            navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment', width: 640 } })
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

app = Flask(__name__)
app.config['SECRET_KEY'] = 'robot_secret'
socketio = SocketIO(app, cors_allowed_origins="*")

@app.route('/')
def index():
    return render_template_string(INDEX_HTML)

@socketio.on('update_hsv')
def handle_hsv_update(data):
    global hsv_lower, hsv_upper
    hsv_lower = np.array(data['lower'])
    hsv_upper = np.array(data['upper'])
    print(f"Update -> Lower: {hsv_lower}, Upper: {hsv_upper}")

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

def calculate_steering(roi_mask, motion_status, speed):
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    
    command = "STOP"
    cx = 0
    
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
    final_status = motion_status
    if command in ["FORWARD", "LEFT", "RIGHT"] and motion_status == "Stopped":
         # Maybe we are stuck? Or just started moving?
         # Check speed threshold
         if speed < 0.5:
             final_status = "STUCK!"
             # command = "STOP" # Optional: Force stop if stuck to protect motors? 
             # For now, just warn.

    print(f"Cmd: {command} | Motion: {final_status} ({speed:.2f})")
    
    return command, final_status

frame_count = 0

@socketio.on('video_frame')
def handle_video_frame(data):
    global frame_count
    try:
        if "," in data:
            _, encoded = data.split(",", 1)
        else:
            encoded = data
        
        nparr = np.frombuffer(base64.b64decode(encoded), np.uint8)
        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        
        if frame is None:
            return

        roi_mask, vis_img, motion_status, speed = detect_path_and_flow(frame)
        command, final_status = calculate_steering(roi_mask, motion_status, speed)
        
        socketio.emit('steering_update', {'command': command, 'motion': final_status})
        
        frame_count += 1
        if frame_count % 3 == 0:
            _, buffer = cv2.imencode('.jpg', vis_img)
            mask_base64 = base64.b64encode(buffer).decode('utf-8')
            socketio.emit('mask_update', mask_base64)
            # Re-emit the raw frame data for other python scripts to consume (throttled to save bandwidth)
            socketio.emit('raw_frame', data)
        
    except Exception as e:
        print(f"Error: {e}")

if __name__ == '__main__':
    if not os.path.exists(SSL_CERT) or not os.path.exists(SSL_KEY):
        try:
            from werkzeug.serving import make_ssl_devcert
            make_ssl_devcert('./ssl', host='0.0.0.0')
        except: pass

    print(f"Starting Robot Server (Advanced CV) on port {PORT}...")
    print(f"Async Mode: {socketio.async_mode}")
    print("Please open https://<YOUR_IP>:5000 in your phone browser.")
    
    kwargs = {'host': '0.0.0.0', 'port': PORT, 'debug': True}
    if os.path.exists(SSL_CERT) and os.path.exists(SSL_KEY):
        if socketio.async_mode in ['eventlet', 'gevent', 'gevent_uwsgi']:
            kwargs['certfile'] = SSL_CERT
            kwargs['keyfile'] = SSL_KEY
        else:
            kwargs['ssl_context'] = (SSL_CERT, SSL_KEY)

    try:
         socketio.run(app, **kwargs)
    except Exception as e:
         print(f"Startup Error: {e}")
