import json
import os
import time
import cv2
import base64
import numpy as np

MAP_FILE = "map_data.json"

class MapManager:
    def __init__(self):
        self.nodes = []
        self.load_map()

    def load_map(self):
        if os.path.exists(MAP_FILE):
            try:
                with open(MAP_FILE, 'r') as f:
                    data = json.load(f)
                    self.nodes = data.get("nodes", [])
                print(f"[Map] Loaded {len(self.nodes)} nodes.")
            except Exception as e:
                print(f"[Map] Error loading map: {e}")
                self.nodes = []
        else:
            print("[Map] No existing map found. Starting fresh.")

    def save_map(self):
        try:
            with open(MAP_FILE, 'w') as f:
                json.dump({"nodes": self.nodes}, f, indent=4)
            print(f"[Map] Saved {len(self.nodes)} nodes to {MAP_FILE}")
        except Exception as e:
            print(f"[Map] Error saving map: {e}")

    def node_exists(self, qr_data):
        """Check if a node with this QR data already exists."""
        for node in self.nodes:
            if node['qr_code'] == qr_data:
                return True
        return False

    def get_node_by_qr(self, qr_data):
        """Retrieve a node by its QR code data."""
        for node in self.nodes:
            if node.get('qr_code') == qr_data:
                return node
        return None


    def add_node(self, qr_data, lidar_data, frame=None):
        """
        Add a new node to the map.
        lidar_data: list of (angle, dist) tuples or dict of sector averages
        frame: cv2 image (will be saved as base64)
        """
        # Only prevent duplicates if it's a specific named location (QR)
        if qr_data and self.node_exists(qr_data):
            print(f"[Map] Node '{qr_data}' already exists. Skipping.")
            return


        # Process Lidar Data into simple summary
        # Assuming lidar_data is the full tick list: [(angle, dist), ...]
        # We calculate avg left/center/right
        if isinstance(lidar_data, list):
            left_dists = [d for a, d in lidar_data if 30 <= a < 70]
            center_dists = [d for a, d in lidar_data if 70 <= a < 110]
            right_dists = [d for a, d in lidar_data if 110 <= a <= 150]
            
            wall_dist = {
                "left": float(np.mean(left_dists)) if left_dists else -1,
                "center": float(np.mean(center_dists)) if center_dists else -1,
                "right": float(np.mean(right_dists)) if right_dists else -1
            }
        elif isinstance(lidar_data, dict):
            wall_dist = lidar_data
        else:
            wall_dist = {}

        # Save Image
        img_str = ""
        if frame is not None:
            # Resize to small thumbnail to save space
            small = cv2.resize(frame, (160, 120))
            _, buffer = cv2.imencode('.jpg', small, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            img_str = base64.b64encode(buffer).decode('utf-8')

        new_node = {
            "id": f"node_{int(time.time())}",
            "timestamp": time.time(),
            "qr_code": qr_data,
            "wall_distance": wall_dist,
            "image": img_str
        }
        
        self.nodes.append(new_node)
        print(f"[Map] Added Node: {qr_data} | Walls: {wall_dist}")
        self.save_map()

# Global Instance
map_manager = MapManager()
