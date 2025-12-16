import cv2
import numpy as np
import base64
import os
from flask import Flask, render_template_string
from flask_socketio import SocketIO
from typing import Callable, Optional

# HTML Template for the Camera Client
INDEX_HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>Camera Feed</title>
    <script src="https://cdnjs.cloudflare.com/ajax/libs/socket.io/4.0.1/socket.io.js"></script>
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <style>
        body { background-color: #222; color: white; text-align: center; font-family: sans-serif; }
        .container { display: flex; flex-direction: column; align-items: center; }
        .video-container { display: flex; gap: 10px; justify-content: center; flex-wrap: wrap; }
        video, canvas { width: 45%; max-width: 320px; border: 2px solid #444; }
        .controls { width: 90%; max-width: 600px; margin-top: 20px; text-align: left; background: #333; padding: 10px; border-radius: 8px;}
        #status { font-size: 1.2em; color: cyan; margin-bottom: 10px; }
    </style>
</head>
<body>
    <h1>Camera Feed</h1>
    <div id="status">Connecting...</div>
    
    <div class="video-container">
        <div>
            <p>Camera</p>
            <video id="videoInput" autoplay playsinline muted></video>
        </div>
    </div>
    
    <canvas id="canvasInput" style="display:none;"></canvas>

    <script>
        const socket = io();
        const video = document.getElementById('videoInput');
        const canvasInput = document.getElementById('canvasInput');
        const contextInput = canvasInput.getContext('2d');
        const statusDisplay = document.getElementById('status');

        socket.on('connect', () => {
             console.log("Connected");
             statusDisplay.innerText = "Connected! Starting camera...";
             startCamera();
        });

        socket.on('disconnect', () => {
             statusDisplay.innerText = "Disconnected";
        });

        socket.on('server_response', (data) => {
            // Can handle server responses here if needed
        });

        function startCamera() {
            navigator.mediaDevices.getUserMedia({ video: { facingMode: 'environment', width: { ideal: 640 }, height: { ideal: 480 } } })
                .then(stream => {
                    video.srcObject = stream;
                    statusDisplay.innerText = "Streaming";
                    setInterval(sendFrame, 100); 
                })
                .catch(err => {
                    alert("Error: " + err);
                    statusDisplay.innerText = "Camera Error: " + err;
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
    </script>
</body>
</html>
"""

class CameraServer:
    def __init__(self, port=5000, ssl_cert="./ssl.crt", ssl_key="./ssl.key", index_html=INDEX_HTML):
        self.port = port
        self.ssl_cert = ssl_cert
        self.ssl_key = ssl_key
        self.index_html = index_html
        self.app = Flask(__name__)
        self.app.config['SECRET_KEY'] = 'camera_secret'
        self.socketio = SocketIO(self.app, cors_allowed_origins="*")
        
        self.frame_callback: Optional[Callable[[np.ndarray], None]] = None
        
        # Register Routes
        self.app.add_url_rule('/', 'index', self.index)
        self.socketio.on_event('video_frame', self.handle_video_frame)

    def index(self):
        return render_template_string(self.index_html)

    def on_frame(self, func: Callable[[np.ndarray], None]):
        """Decorator/Method to register a frame processing callback."""
        self.frame_callback = func
        return func

    def handle_video_frame(self, data):
        try:
            if "," in data:
                _, encoded = data.split(",", 1)
            else:
                encoded = data
            
            nparr = np.frombuffer(base64.b64decode(encoded), np.uint8)
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            
            if frame is None:
                return

            # Force Landscape
            h, w, _ = frame.shape
            if h > w:
                frame = cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE)

            # Call registered callback
            if self.frame_callback:
                self.frame_callback(frame)
            
        except Exception as e:
            print(f"Error handling frame: {e}")

    def emit(self, event, data):
        """Emit socket event to clients."""
        self.socketio.emit(event, data)

    def run(self):
        # Generate SSL if missing (for dev)
        if not os.path.exists(self.ssl_cert) or not os.path.exists(self.ssl_key):
            try:
                from werkzeug.serving import make_ssl_devcert
                make_ssl_devcert('./ssl', host='0.0.0.0')
            except: pass

        print(f"Starting Camera Server on port {self.port}...")
        print(f"Async Mode: {self.socketio.async_mode}")
        print("Please open https://<YOUR_IP>:5000 in your phone browser.")
        
        kwargs = {'host': '0.0.0.0', 'port': self.port, 'debug': True}
        if os.path.exists(self.ssl_cert) and os.path.exists(self.ssl_key):
            if self.socketio.async_mode in ['eventlet', 'gevent', 'gevent_uwsgi']:
                kwargs['certfile'] = self.ssl_cert
                kwargs['keyfile'] = self.ssl_key
            else:
                kwargs['ssl_context'] = (self.ssl_cert, self.ssl_key)

        try:
             self.socketio.run(self.app, **kwargs)
        except Exception as e:
             print(f"Startup Error: {e}")

if __name__ == "__main__":
    # Test Example
    server = CameraServer()
    
    @server.on_frame
    def process(frame):
        cv2.imshow("Test Feed", frame)
        cv2.waitKey(1)
        
    server.run()
