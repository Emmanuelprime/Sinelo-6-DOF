"""
Simple test script for Sinelo Runtime
"""

import time
from sinelo import SineloRuntime


def wait_for_move(sinelo, timeout=30.0):
    """Helper to wait for movement completion."""
    try:
        sinelo._wait_for_completion(timeout=timeout)
        print("  Movement completed successfully!")
        return True
    except Exception as e:
        print(f"  Movement failed: {e}")
        return False


def main():
    """Test the runtime."""
    
    # Create runtime with debug enabled
    sinelo = SineloRuntime(port='COM19')
    sinelo.set_debug(True)
    
    try:
        # Start
        sinelo.start()
        time.sleep(2)
        
        print("\n" + "="*50)
        print("SINELO ARM TEST")
        print("="*50 + "\n")
        
        # Test 1: Move base
        print("Test 1: Moving base to 45 degrees...")
        sinelo.move_joint('base', 45)
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Test 2: Move shoulder
        print("\nTest 2: Moving shoulder to 45 degrees...")
        sinelo.move_joint('shoulder', 45)
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Test 3: Move elbow
        print("\nTest 3: Moving elbow to 45 degrees...")
        sinelo.move_joint('elbow', 45)
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Test 4: Move gripper
        print("\nTest 4: Moving gripper to 45 degrees...")
        sinelo.move_joint('gripper', 45)
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Get final positions
        print("\nFinal positions:")
        positions = sinelo.get_positions()
        print(f"  Base: {positions[0]}, Shoulder: {positions[1]}, Elbow: {positions[2]}")
        print(f"  Wrist: {positions[3]}, Twist: {positions[4]}, Gripper: {positions[5]}")
        
        # Test 5: Move all joints together
        print("\nTest 5: Moving all joints to position...")
        print("  Target: [90, 130, 180, 0, 90, 60]")
        sinelo.move_all([90, 130, 180, 0, 90, 60])
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Get positions after all move
        print("\nPositions after all move:")
        positions = sinelo.get_positions()
        print(f"  Base: {positions[0]}, Shoulder: {positions[1]}, Elbow: {positions[2]}")
        print(f"  Wrist: {positions[3]}, Twist: {positions[4]}, Gripper: {positions[5]}")
        
        # Test 6: Home
        print("\nTest 6: Homing all joints...")
        sinelo.home()
        if not wait_for_move(sinelo):
            print("  Skipping remaining tests...")
            return
        time.sleep(0.5)
        
        # Get positions after home
        print("\nHome positions:")
        positions = sinelo.get_positions()
        print(f"  Base: {positions[0]}, Shoulder: {positions[1]}, Elbow: {positions[2]}")
        print(f"  Wrist: {positions[3]}, Twist: {positions[4]}, Gripper: {positions[5]}")
        
        print("\n" + "="*50)
        print("ALL TESTS COMPLETED SUCCESSFULLY!")
        print("="*50)
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()
    finally:
        sinelo.stop()
        print("\nRuntime stopped")


if __name__ == "__main__":
    main()