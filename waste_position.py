import cv2
import numpy as np
from ultralytics import YOLO

class WasteDetector:
    def __init__(self, model_path="models/best.pt"):
        print(f"[WasteDetector] Loading YOLO model: {model_path}")
        try:
            self.model = YOLO(model_path)
            print("[WasteDetector] Model loaded successfully.")
        except Exception as e:
            print(f"[WasteDetector] ERROR: Could not load model: {e}")
            self.model = None

    def detect(self, frame):
        """
        Run inference on a frame.
        Returns a list of dicts: {'xyxy': [x1,y1,x2,y2], 'conf': float, 'cls': int, ...}
        """
        if self.model is None or frame is None:
            return []

        results = self.model(frame, verbose=False)
        final_detections = []
        
        height, width = frame.shape[:2]

        for result in results:
            boxes = result.boxes
            for box in boxes:
                # bounding box
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                
                # confidence
                conf = float(box.conf[0])
                
                # class
                cls = int(box.cls[0])
                
                det = {
                    "xyxy": [x1, y1, x2, y2],
                    "conf": conf,
                    "cls": cls,
                    "img_width": width,
                    "img_height": height,
                    "box": [int(x1), int(y1), int(x2-x1), int(y2-y1)] # For compatibility if needed
                }
                final_detections.append(det)
                
        return final_detections

# For backward compatibility if other scripts call run_model_on_one_frame
def run_model_on_one_frame(model_path="models/best.pt"): 
    detector = WasteDetector(model_path)
    # create a mock frame or load from file for testing
    img_path = "testing_image/test_02.jpeg"
    frame = cv2.imread(img_path)
    if frame is None:
        print("Test image not found.")
        return []
    return detector.detect(frame)

if __name__ == "__main__":
    dets = run_model_on_one_frame()
    print("Detections:", dets)