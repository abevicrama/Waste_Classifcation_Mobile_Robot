import base64
import cv2
import numpy as np
import os
from flask import Flask, render_template
from flask_socketio import SocketIO, emit

app = Flask(__name__)
app.config['SECRET_KEY'] = 'secret!'
socketio = SocketIO(app, cors_allowed_origins="*")

@app.route('/')
def index():
    return render_template('index.html')

@socketio.on('video_frame')
def handle_video_frame(data):
    # Decode the base64 image
    try:
        # Data comes as "data:image/jpeg;base64,..."
        header, encoded = data.split(",", 1)
        nparr = np.frombuffer(base64.b64decode(encoded), np.uint8)
        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

        # Process the frame (e.g., display it)
        # Note: cv2.imshow might not work well in a headless environment or if not running on the main thread
        # For a real robot, you might process this frame for object detection, etc.
        
        # For demonstration, we'll just print that we received a frame
        # print("Received frame")
        
        # If running on a desktop with a monitor, you can uncomment this to see the stream:
        cv2.imshow('Server View', frame)
        cv2.waitKey(1)
        
    except Exception as e:
        print(f"Error processing frame: {e}")

if __name__ == '__main__':
    # Generate a self-signed certificate for HTTPS
    # This is required because browsers block camera access on insecure (HTTP) connections
    # unless it's localhost.
    cert_file = 'cert.pem'
    key_file = 'key.pem'

    if not os.path.exists(cert_file) or not os.path.exists(key_file):
        print("Generating self-signed certificate for HTTPS...")
        from werkzeug.serving import make_ssl_devcert
        make_ssl_devcert('./ssl', host='0.0.0.0')
        # make_ssl_devcert generates 'ssl.crt' and 'ssl.key'
        cert_file = './ssl.crt'
        key_file = './ssl.key'
    else:
        # If you have your own certs, use them
        pass

    print(f"Starting server with HTTPS. Please accept the security warning on your phone.")
    print(f"Cert: {cert_file}, Key: {key_file}")
    
    # host='0.0.0.0' allows access from other devices on the network
    # We pass certfile and keyfile for SSL
    socketio.run(app, host='0.0.0.0', port=5000, debug=True, certfile=cert_file, keyfile=key_file)
