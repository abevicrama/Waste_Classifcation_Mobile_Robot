import json
import base64
import os

MAP_FILE = "map_data.json"
OUTPUT_DIR = "map_images"

def export_images():
    if not os.path.exists(MAP_FILE):
        print(f"File {MAP_FILE} not found.")
        return

    if not os.path.exists(OUTPUT_DIR):
        os.makedirs(OUTPUT_DIR)
        print(f"Created directory: {OUTPUT_DIR}")

    try:
        with open(MAP_FILE, 'r') as f:
            data = json.load(f)
            nodes = data.get("nodes", [])

        print(f"Found {len(nodes)} nodes in map.")

        for i, node in enumerate(nodes):
            img_str = node.get("image", "")
            node_id = node.get("qr_code") or node.get("id", "unknown")
            # Sanitize filename
            safe_name = "".join([c for c in node_id if c.isalpha() or c.isdigit() or c in (' ', '_', '-')]).strip()
            
            if img_str:
                try:
                    img_data = base64.b64decode(img_str)
                    filename = f"{OUTPUT_DIR}/{i}_{safe_name}.jpg"
                    with open(filename, 'wb') as img_f:
                        img_f.write(img_data)
                    print(f"Saved: {filename}")
                except Exception as e:
                    print(f"Error decoding image for node {node_id}: {e}")
            else:
                print(f"Node {node_id} has no image data.")

    except Exception as e:
        print(f"Error reading JSON: {e}")

if __name__ == "__main__":
    export_images()
