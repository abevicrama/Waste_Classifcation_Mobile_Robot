import socketio
import time
import base64
import cv2
import numpy as np

# Create a dummy black image
dummy_img = np.zeros((480, 640, 3), dtype=np.uint8)
_, buffer = cv2.imencode('.jpg', dummy_img)
img_str = base64.b64encode(buffer).decode('utf-8')
data_url = "data:image/jpeg;base64," + img_str


def run_test():
    try:
        # Create a session with verify=False
        import requests
        session = requests.Session()
        session.verify = False
        
        # Connect using this session
        sio = socketio.Client(http_session=session)

        @sio.event
        def connect():
            print("Connected to Server")

        @sio.event
        def steering_update(data):
            print(f"Server says: {data}")
            if "DECIDED" in data['motion']:
                print("Test Success! Decision Received.")
                sio.disconnect()
        
        @sio.event
        def disconnect():
            print("Disconnected")

        # Ignore SSL warnings for self-signed certs
        sio.connect('https://localhost:5000', socketio_path='socket.io')
        
        # Send frames for 5 seconds (enough for sweep)
        for i in range(50):
            if not sio.connected:
                break
            sio.emit('video_frame', data_url)
            time.sleep(0.1)
            
    except Exception as e:
        print(f"Test Error: {e}")
    finally:
        try:
            if sio.connected:
                sio.disconnect()
        except:
            pass

if __name__ == '__main__':
    # Patch for self-signed certificates in socketio/requests
    import urllib3
    urllib3.disable_warnings()
    run_test()
