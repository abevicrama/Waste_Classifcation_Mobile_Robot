import cv2
import numpy as np
import sys
import os

# Mock the config if needed or just use as is
# We need to suppress the server Init if possible, but it's global.
# Hopefully it doesn't block import.


try:
    import path_decide
    print("Import successful")
    
    # FORCE MOCK MODE
    print("Forcing Mock Mode for Testing...")
    path_decide.IS_HARDWARE_READY = False
    path_decide.factory = None
    path_decide.lidar = path_decide.LidarScanner() # Re-init as mock
    
except Exception as e:
    print(f"Import failed: {e}")
    sys.exit(1)


def test_sweep():
    print("Testing Lidar Sweep...")
    path_decide.lidar.start_scan()
    
    scan_data = []
    
    # Run loop
    for i in range(100):
        state, dist, data = path_decide.lidar.tick()
        print(f"Tick {i}: State={state}, Dist={dist}, Pts={len(data)}")
        if state == "DONE":
            scan_data = data
            break
            
    if state != "DONE":
        print("Test FAILED: Sweep did not finish in 100 ticks.")
        return
        
    print(f"Sweep Finished. Collected {len(scan_data)} points.")
    
    # Mock some data for analysis
    # Let's pretend Left is Clear, Center is Blocked, Right is Blocked
    # Scan data: (angle, dist)
    # We will overwrite scan_data for specific test cases
    
    print("\n--- TEST CASE 1: Path Clear Forward ---")
    mock_data = []
    # 30-150. 
    # Left (30-70): 3.0m
    # Center (70-110): 3.0m
    # Right (110-150): 3.0m
    for a in range(30, 151, 10):
        mock_data.append((a, 3.0))
        
    # Mock Visual: Forward
    # We can't easily mock roi_mask to findContours without creating an image.
    # So we will rely on analyze_and_decide to process it.
    # Let's create a dummy mask with a rectangle in center.
    mask_forward = np.zeros((240, 320), dtype=np.uint8)
    cv2.rectangle(mask_forward, (150, 40), (170, 200), 255, -1)
    
    decision, reason = path_decide.analyze_and_decide(mock_data, mask_forward)
    print(f"Decision: {decision} ({reason}) -> Expected: FORWARD")
    
    print("\n--- TEST CASE 2: Center Blocked (Obstacle) ---")
    mock_data_blocked = []
    for a in range(30, 151, 10):
        if 70 <= a <= 110:
            mock_data_blocked.append((a, 0.2)) # Blocked
        else:
            mock_data_blocked.append((a, 3.0))
            
    decision, reason = path_decide.analyze_and_decide(mock_data_blocked, mask_forward)
    print(f"Decision: {decision} ({reason}) -> Expected: NOT Forward (Maybe Left/Right or Stop)")
    
    print("\n--- TEST CASE 3: Visual Left, Path Clear ---")
    mask_left = np.zeros((240, 320), dtype=np.uint8)
    cv2.rectangle(mask_left, (10, 40), (50, 200), 255, -1)
    
    decision, reason = path_decide.analyze_and_decide(mock_data, mask_left)
    print(f"Decision: {decision} ({reason}) -> Expected: LEFT")

if __name__ == "__main__":
    test_sweep()
