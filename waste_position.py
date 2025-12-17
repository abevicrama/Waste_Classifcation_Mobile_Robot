# import cv2
# import numpy as np
# import os
# from typing import List, Dict, Any

# # --- CONFIGURATION ---
# CLASS_NAMES = ["waste"] 
# MODEL_PATH = "models/best2.onnx"
# INPUT_SIZE = (640, 640)
# CONF_THRESHOLD = 0.25
# NMS_THRESHOLD = 0.45

# class WasteDetector:
#     def __init__(self, model_path: str = MODEL_PATH):
#         self.model_path = model_path
#         self.net = None
#         self._load_model()

#     def _load_model(self):
#         if not os.path.exists(self.model_path):
#             print(f"[WasteDetector] Warning: Model not found at {self.model_path}")
#             return
        
#         try:
#             self.net = cv2.dnn.readNetFromONNX(self.model_path)
#             print("[WasteDetector] Model loaded successfully.")
#         except Exception as e:
#             print(f"[WasteDetector] Error loading model: {e}")
#             self.net = None

#     def detect(self, frame: np.ndarray) -> List[Dict[str, Any]]:
#         if self.net is None:
#             return []
        
#         if frame is None:
#             return []

#         img_height, img_width = frame.shape[:2]

#         # Preprocess
#         blob = cv2.dnn.blobFromImage(frame, 1/255.0, INPUT_SIZE, swapRB=True, crop=False)
#         self.net.setInput(blob)

#         # Inference
#         outputs = self.net.forward()
        
#         # Post-Processing
#         outputs = np.transpose(np.squeeze(outputs))
        
#         boxes = []
#         confidences = []
#         class_ids = []

#         x_factor = img_width / INPUT_SIZE[0]
#         y_factor = img_height / INPUT_SIZE[1]

#         rows = outputs.shape[0]
#         max_conf_frame = 0.0

#         for i in range(rows):
#             classes_scores = outputs[i][4:] 
#             max_score = np.amax(classes_scores)
#             if max_score > max_conf_frame: max_conf_frame = max_score

#             if max_score >= CONF_THRESHOLD:
#                 class_id = np.argmax(classes_scores)
#                 x, y, w, h = outputs[i][0], outputs[i][1], outputs[i][2], outputs[i][3]

#                 left = int((x - w / 2) * x_factor)
#                 top = int((y - h / 2) * y_factor)
#                 width = int(w * x_factor)
#                 height = int(h * y_factor)

#                 boxes.append([left, top, width, height])
#                 confidences.append(float(max_score))
#                 class_ids.append(class_id)

#         indices = cv2.dnn.NMSBoxes(boxes, confidences, CONF_THRESHOLD, NMS_THRESHOLD)

#         final_detections = []
#         if len(indices) > 0:
#             for i in indices.flatten():
#                 box = boxes[i]
#                 (left, top, width, height) = box
                
#                 det = {
#                     "xyxy": [float(left), float(top), float(left + width), float(top + height)],
#                     "conf": confidences[i],
#                     "cls": int(class_ids[i]),
#                     "img_width": img_width,
#                     "img_height": img_height,
#                     "box": box # Friendly format
#                 }
#                 final_detections.append(det)

#         if len(final_detections) == 0:
#              print(f"[WasteDetector DEBUG] No detections. Max conf: {max_conf_frame:.2f}")

#         return final_detections

# waste_detector = WasteDetector()


# -------------------------------------------------------------
#                   NEW PT MODEL IMPLEMENTATION
# -------------------------------------------------------------

import cv2
import numpy as np
import os # Keep os for run_model_on_one_frame
from ultralytics import YOLO
from typing import List, Dict, Any

MODEL_PATH = "models/best.pt"
CONF_THRESHOLD = 0.45

class WasteDetector:
    def __init__(self, model_path: str = MODEL_PATH):
        self.model = YOLO(model_path)
        print("[WasteDetector] Model loaded successfully.")

    def detect(self, frame: np.ndarray) -> List[Dict[str, Any]]:
        results = self.model(frame, verbose=False, conf=CONF_THRESHOLD)
        final_detections = []
        
        img_height, img_width = frame.shape[:2]
        
        # Check if there are detections
        if len(results) > 0:
            result = results[0]
            boxes = result.boxes
            
            # If nothing detected
            if len(boxes) == 0:
                 print(f"[WasteDetector DEBUG] No detections.")
                 return []

            for box in boxes:
                # Bounding box coordinates
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                
                # Confidence
                conf = float(box.conf[0])
                
                # Class ID
                cls = int(box.cls[0])
                
                # Setup output format compatible with main.py
                width = x2 - x1
                height = y2 - y1
                
                det = {
                    "xyxy": [x1, y1, x2, y2],
                    "conf": conf,
                    "cls": cls,
                    "img_width": img_width,
                    "img_height": img_height,
                    "box": [int(x1), int(y1), int(width), int(height)]
                }
                final_detections.append(det)
                
        return final_detections

# Singleton Instance (Optional, but useful for keeping backward compatibility)
waste_detector = WasteDetector()

def run_model_on_one_frame(model_path: str = MODEL_PATH):
    # Backward compatibility wrapper for testing
    img_path = "testing_image/test_02.jpeg"
    if os.path.exists(img_path):
        frame = cv2.imread(img_path)
        detector = WasteDetector(model_path)
        dets = detector.detect(frame)
        
        # Visualization for standalone test
        for d in dets:
            x, y, w, h = d['box']
            cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        
        cv2.imwrite("last_detection.jpg", frame)
        return dets
    else:
        print("Test image not found.")
        return []

if __name__ == "__main__":
    dets = run_model_on_one_frame()
    print("Detections:", dets)