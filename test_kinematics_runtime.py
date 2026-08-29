import math
from sinelo_kinematics.forward_kinematics import ForwardKinematics
from sinelo_kinematics.sqp_solver import SQPSolver

def solve_ik(ik_solver, target, joint_limits):
    print(f"Target: ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f})")
    
    result = ik_solver.solve(
        target_position=target,
        joint_limits=joint_limits,
        weight_position=1000.0,
        weight_velocity=0.001,
        weight_joint_center=0.001,
        prefer_center=True,
        multi_start=True,
        num_random_starts=20,
        position_threshold=0.05
    )
    
    status = "SUCCESS" if result['success'] else "FAILED"
    print(f"{status} - Error: {result['position_error']:.6f} cm")
    print(f"Angles: {[round(a, 2) for a in result['solution_deg']]} deg")
    print(f"Position: ({result['final_position'][0]:.2f}, {result['final_position'][1]:.2f}, {result['final_position'][2]:.2f})")
    print("-" * 50)
    
    return result

def main():
    fk = ForwardKinematics()
    ik_solver = SQPSolver(fk_solver=fk, max_iterations=1000, tolerance=1e-8, verbose=False)
    joint_limits = [(0, math.pi)] * 4
    
    print("=" * 50)
    print("IK SOLVER")
    print("=" * 50)
    
    home_pos = fk.compute_forward_kinematics_for_angles_deg([0, 0, 0, 0])
    print(f"Home position: ({home_pos[0]:.2f}, {home_pos[1]:.2f}, {home_pos[2]:.2f})")
    print("=" * 50)
    
    tests = [(-7.5, 0.0, 31.2), (0.0, 25.0, 15.0)]
    for i, target in enumerate(tests, 1):
        print(f"\nTest {i}:")
        solve_ik(ik_solver, target, joint_limits)
    
    print("\n" + "=" * 50)
    print("INTERACTIVE MODE")
    print("=" * 50)
    print("Enter: x, y, z  |  Commands: q=quit, h=help")
    print("=" * 50)
    
    results = []
    count = 1
    
    while True:
        cmd = input(f"\n[{count}] Enter target: ").strip()
        
        if cmd.lower() in ['q', 'quit', 'exit']:
            break
        elif cmd.lower() == 'h':
            print("Format: x, y, z  (e.g., 10, -5, 20)")
            continue
        
        try:
            parts = [float(x.strip()) for x in cmd.replace('(', '').replace(')', '').split(',')]
            if len(parts) != 3:
                print("Need 3 numbers")
                continue
            target = tuple(parts)
        except:
            print("Invalid input")
            continue
        
        print(f"\nTarget #{count}:")
        result = solve_ik(ik_solver, target, joint_limits)
        results.append((count, target, result['success'], result['position_error']))
        count += 1
    
    if results:
        print("\n" + "=" * 50)
        print("SUMMARY")
        print("=" * 50)
        successful = sum(1 for r in results if r[2])
        print(f"Total: {len(results)}  Success: {successful}  Rate: {successful/len(results)*100:.1f}%")
        for r in results:
            print(f"{'OK' if r[2] else 'FAIL'} #{r[0]}: ({r[1][0]:.2f}, {r[1][1]:.2f}, {r[1][2]:.2f}) -> {r[3]:.6f} cm")
    
    print("\nDone!")

if __name__ == "__main__":
    main()