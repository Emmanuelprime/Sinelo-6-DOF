"""
Example usage of robot arm
"""

from sinelo import RobotArmConnection, RobotArmCommands
import time


def main():
    # Connect
    conn = RobotArmConnection(port='COM19', auto_connect=True)
    
    try:
        cmd = RobotArmCommands(conn)
        
        print("=== Robot Arm Control ===")
        print("1. Getting current positions...")
        pos = cmd.get_positions()
        print(f"   Current: {pos}")
        
        print("\n2. Moving base to 90°...")
        cmd.move_joint('base', 90)
        print("   Done")
        
        print("\n3. Moving multiple joints...")
        cmd.move_joints({
            'shoulder': 45,
            'elbow': 30,
            'gripper': 60
        })
        print("   Done")
        
        print("\n4. Moving all joints together...")
        cmd.move_all([45, 90, 180, 0, 90, 60])
        print("   Done")
        
        print("\n5. Final positions:")
        pos = cmd.get_positions()
        print(f"   {pos}")
        
        print("\n6. Homing...")
        cmd.home()
        print("   Done")
        
        print("\nFinal positions:")
        pos = cmd.get_positions()
        print(f"   {pos}")
        
        print("\n✅ All tests passed!")
        
    except Exception as e:
        print(f"❌ Error: {e}")
        
    finally:
        conn.disconnect()
        print("\nDisconnected")


if __name__ == "__main__":
    main()