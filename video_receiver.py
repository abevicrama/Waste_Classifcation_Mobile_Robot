
import socketio
import cv2
import numpy as np
import base64

# Simple SocketIO Client to receive video frames from cameraRead.py
sio = socketio.Client(ssl_verify=False)

@sio.event
def connect():
    print("Connected to Robot Server!")

@sio.event
def disconnect():
    print("Disconnected from Server")

@sio.on('video_frame') # Warning: The server receives 'video_frame', but currently does NOT broadcast it back unless we added the 'raw_frame' emit.
def on_video_input(data):
    # This might not be triggered if the server doesn't broadcast 'video_frame'
    pass

@sio.on('raw_frame')
def on_raw_frame(data):
    try:
        if "," in data:
            _, encoded = data.split(",", 1)
        else:
            encoded = data
        
        nparr = np.frombuffer(base64.b64decode(encoded), np.uint8)
        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        
        if frame is not None:
            cv2.imshow("Remote Video Feed", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                sio.disconnect()
    except Exception as e:
        print(f"Frame Error: {e}")

@sio.on('mask_update')
def on_mask_update(data):
    try:
        nparr = np.frombuffer(base64.b64decode(data), np.uint8)
        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        
        if frame is not None:
            cv2.imshow("Processed Mask", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                sio.disconnect()
    except Exception as e:
        print(f"Mask Error: {e}")

@sio.on('steering_update')
def on_steering(data):
    print(f"Steering: {data}")

if __name__ == '__main__':
    # Add 'ws://' or 'wss://' depending on your config. 
    # cameraRead.py uses SSL by default if keys exist, so we might need wss:// and ignore validation
    try:
        # Note: If cameraRead.py is using self-signed certs, we might need to bypass verification
        # The standard socketio client might struggle with self-signed certs unless configured 
        print("Connecting to localhost:5000...")
        sio.connect('https://localhost:5000', socketio_path='/socket.io')
        sio.wait()
    except Exception as e:
        print(f"Connection failed: {e}")
        print("Trying http:// (if SSL was not enabled)...")
        try:
            sio.connect('http://localhost:5000')
            sio.wait()
        except Exception as e2:
             print(f"HTTP Connection failed too: {e2}")
