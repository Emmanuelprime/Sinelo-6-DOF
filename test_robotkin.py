from sinelo_kinematics.forward_kinematics import ForwardKinematics
from sinelo_kinematics.sqp_solver import SQPSolver
from sinelo.runtime import SineloRuntime
import time

def wait_for_move(sinelo, timeout=30.0):
    try:
        sinelo._wait_for_completion(timeout=timeout)
        print("  Movement completed successfully!")
        return True
    except Exception as e:
        print(f"  Movement failed: {e}")
        return False

fk = ForwardKinematics()
solver = SQPSolver(fk_solver=fk)
sinelo = SineloRuntime(port='COM19')
sinelo.set_debug(True)
sinelo.start()
time.sleep(2)

print("\nEnter target positions as: x, y, z")
print("Example: 15, 15, 0")
print("Type 'q' to quit\n")

try:
    while True:
        cmd = input(">> ").strip()
        
        if cmd.lower() == 'q':
            break
        
        try:
            parts = [float(x.strip()) for x in cmd.split(',')]
            if len(parts) != 3:
                print("Need 3 numbers: x, y, z")
                continue
            target = tuple(parts)
        except:
            print("Invalid input. Use: x, y, z")
            continue
        
        print(f"\nTarget: {target}")
        
        result = solver.solve(target)
        
        if not result['success']:
            print("IK failed")
            continue
        
        angles = [int(a) for a in result['solution_deg'][:4]]
        print(f"Angles: {angles}")
        
        print("Moving...")
        sinelo.move_all(angles + [180, 80])
        
        if wait_for_move(sinelo):
            print("Move complete!")
        else:
            print("Move timed out")
        
        positions = sinelo.get_positions()
        print(f"Positions: {positions}")

except KeyboardInterrupt:
    print("\nStopping...")

sinelo.home()
wait_for_move(sinelo)
sinelo.stop()
print("Done!")