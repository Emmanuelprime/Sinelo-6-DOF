"""
Inverse Kinematics Solver for Sinelo Robot Arm
SQP-based solver with multi-start capability

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
"""

import numpy as np
import math
from typing import Tuple, List, Optional, Dict
from scipy.optimize import minimize, Bounds

from .forward_kinematics import ForwardKinematics
from .jacobian import Jacobian


class IKSolver:
    """
    Inverse Kinematics solver for Sinelo arm using SQP optimization.
    
    Features:
    - Multi-start to avoid local minima
    - Joint limit constraints
    - Safety margins for servos
    - Workspace checking
    - Optimization history tracking
    """
    
    def __init__(self,
                 fk_solver: ForwardKinematics,
                 max_iterations: int = 500,
                 tolerance: float = 1e-6,
                 verbose: bool = False):
        """
        Initialize the IK solver.
        
        Args:
            fk_solver: ForwardKinematics instance
            max_iterations: Maximum optimization iterations
            tolerance: Convergence tolerance
            verbose: Print progress
        """
        self.fk = fk_solver
        self.jacobian = Jacobian(fk_solver)
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.verbose = verbose
        
        self.num_joints = fk_solver.num_joints
        self.joint_limits_rad = fk_solver.get_joint_limits_rad()
        
        # History tracking
        self._history = []
        self._objective_history = []
        self._position_error_history = []
        
        # Best solution
        self.best_solution = None
        self.best_error = float('inf')
    
    def _generate_initial_guesses(self, num_guesses: int = 10) -> List[np.ndarray]:
        """
        Generate multiple initial guesses to avoid local minima.
        
        Args:
            num_guesses: Number of initial guesses
            
        Returns:
            List of joint angle arrays in radians
        """
        guesses = []
        
        # 1. Center position (90° for all joints)
        guesses.append(np.array([np.pi/2] * self.num_joints))
        
        # 2. Random guesses within limits
        for _ in range(max(3, num_guesses - 2)):
            random_angles = np.random.uniform(
                [lim[0] + 0.1 for lim in self.joint_limits_rad],
                [lim[1] - 0.1 for lim in self.joint_limits_rad],
                self.num_joints
            )
            guesses.append(random_angles)
        
        # 3. Pattern-based guesses
        patterns = [
            # Joint 1 positions
            [np.pi/6, np.pi/2, np.pi/2, np.pi/2],
            [np.pi/3, np.pi/2, np.pi/2, np.pi/2],
            [2*np.pi/3, np.pi/2, np.pi/2, np.pi/2],
            [5*np.pi/6, np.pi/2, np.pi/2, np.pi/2],
            
            # Joint 2 positions
            [np.pi/2, np.pi/6, np.pi/2, np.pi/2],
            [np.pi/2, np.pi/3, np.pi/2, np.pi/2],
            [np.pi/2, 2*np.pi/3, np.pi/2, np.pi/2],
            [np.pi/2, 5*np.pi/6, np.pi/2, np.pi/2],
            
            # Joint 3 positions
            [np.pi/2, np.pi/2, np.pi/6, np.pi/2],
            [np.pi/2, np.pi/2, np.pi/3, np.pi/2],
            [np.pi/2, np.pi/2, 2*np.pi/3, np.pi/2],
            [np.pi/2, np.pi/2, 5*np.pi/6, np.pi/2],
            
            # Joint 4 positions
            [np.pi/2, np.pi/2, np.pi/2, np.pi/6],
            [np.pi/2, np.pi/2, np.pi/2, np.pi/3],
            [np.pi/2, np.pi/2, np.pi/2, 2*np.pi/3],
            [np.pi/2, np.pi/2, np.pi/2, 5*np.pi/6],
        ]
        guesses.extend([np.array(p) for p in patterns])
        
        return guesses
    
    def _objective(self, q: np.ndarray, target_pos: np.ndarray, 
                   weight_position: float = 100.0) -> float:
        """
        Objective function for optimization.
        
        Minimizes position error with joint centering preference.
        """
        # Position error
        current_pos = self.fk.compute_position_rad(q)
        position_error = np.linalg.norm(target_pos - np.array(current_pos))
        pos_term = weight_position * position_error**2
        
        # Store error history
        self._position_error_history.append(position_error)
        
        # Joint centering (prefer 90°)
        center = np.array([np.pi/2] * self.num_joints)
        center_term = 0.001 * np.linalg.norm(q - center)**2
        
        # Penalty near joint limits
        limit_penalty = 0
        margin = 0.05  # 5% margin
        for i, (lim_min, lim_max) in enumerate(self.joint_limits_rad):
            range_lim = lim_max - lim_min
            if q[i] < lim_min + margin * range_lim:
                limit_penalty += 1000 * (lim_min + margin * range_lim - q[i])**2
            elif q[i] > lim_max - margin * range_lim:
                limit_penalty += 1000 * (q[i] - (lim_max - margin * range_lim))**2
        
        objective_value = pos_term + center_term + limit_penalty
        self._objective_history.append(objective_value)
        
        return objective_value
    
    def solve(self,
              target_pos: Tuple[float, float, float],
              initial_guess: Optional[List[float]] = None,
              safety_margin_deg: float = 5.0,
              multi_start: bool = True,
              num_random_starts: int = 10,
              position_threshold: float = 0.05,
              max_iterations: Optional[int] = None) -> Dict:
        """
        Solve the IK problem.
        
        Args:
            target_pos: [x, y, z] target position in cm
            initial_guess: Initial joint angles in radians
            safety_margin_deg: Safety margin from limits in degrees
            multi_start: Try multiple initial guesses
            num_random_starts: Number of random starts
            position_threshold: Position error threshold for success
            max_iterations: Max iterations (overrides default)
            
        Returns:
            Dictionary with solution and metadata
        """
        # Use default max_iterations if not specified
        if max_iterations is None:
            max_iterations = self.max_iterations
        
        target = np.array(target_pos)
        
        # Apply safety margins to joint limits
        safety_margin_rad = math.radians(safety_margin_deg)
        bounds_limits = []
        
        for lim_min, lim_max in self.joint_limits_rad:
            min_lim = lim_min + safety_margin_rad
            max_lim = lim_max - safety_margin_rad
            
            # Ensure limits don't cross
            if min_lim >= max_lim:
                center = (lim_min + lim_max) / 2
                min_lim = center - 0.01
                max_lim = center + 0.01
            
            bounds_limits.append((min_lim, max_lim))
        
        lb = np.array([lim[0] for lim in bounds_limits])
        ub = np.array([lim[1] for lim in bounds_limits])
        
        # Reset history
        self._history = []
        self._objective_history = []
        self._position_error_history = []
        self.best_solution = None
        self.best_error = float('inf')
        
        # Generate initial guesses
        if initial_guess is not None:
            initial_guesses = [np.array(initial_guess)]
        elif multi_start:
            initial_guesses = self._generate_initial_guesses(num_random_starts)
        else:
            initial_guesses = [np.array([np.pi/2] * self.num_joints)]
        
        # Try each initial guess
        best_result = None
        best_error = float('inf')
        
        for idx, q0 in enumerate(initial_guesses):
            q0 = np.clip(q0, lb, ub)
            
            if self.verbose and idx % 5 == 0:
                print(f"  Trying guess {idx+1}/{len(initial_guesses)}")
            
            try:
                result = minimize(
                    lambda q: self._objective(q, target),
                    q0,
                    method='SLSQP',
                    bounds=Bounds(lb, ub),
                    options={
                        'maxiter': max_iterations,
                        'ftol': self.tolerance,
                        'disp': False
                    }
                )
                
                if result.success:
                    solution = result.x
                    final_pos = self.fk.compute_position_rad(solution)
                    position_error = np.linalg.norm(target - np.array(final_pos))
                    
                    if position_error < best_error:
                        best_error = position_error
                        best_result = result
                        
                        if self.verbose:
                            print(f"  New best error: {position_error:.6f}")
                        
                        # Early exit if good solution found
                        if position_error < position_threshold:
                            if self.verbose:
                                print(f"  Good solution found (error < {position_threshold})")
                            break
                        
            except Exception as e:
                if self.verbose:
                    print(f"  Failed: {e}")
                continue
        
        # Use fallback if no solution
        if best_result is None:
            result = minimize(
                lambda q: self._objective(q, target),
                initial_guesses[0],
                method='SLSQP',
                bounds=Bounds(lb, ub),
                options={
                    'maxiter': max_iterations,
                    'ftol': self.tolerance,
                    'disp': False
                }
            )
            best_result = result
        
        # Store solution
        solution = best_result.x
        self._history.append(solution.copy())
        self.best_solution = solution
        
        # Compute final results
        final_pos = self.fk.compute_position_rad(solution)
        position_error = np.linalg.norm(target - np.array(final_pos))
        self.best_error = position_error
        
        # Prepare result dictionary
        return {
            'solution': solution,
            'solution_deg': [math.degrees(a) for a in solution],
            'position_error': position_error,
            'final_position': final_pos,
            'iterations': best_result.nit,
            'success': best_result.success and position_error < position_threshold,
            'message': best_result.message,
            'target': target.tolist(),
            'joint_limits': bounds_limits,
            'history': np.array(self._history) if self._history else None,
            'objective_history': np.array(self._objective_history),
            'position_error_history': np.array(self._position_error_history),
        }
    
    def solve_with_workspace_check(self,
                                   target_pos: Tuple[float, float, float],
                                   safety_margin_deg: float = 5.0,
                                   num_samples: int = 200,
                                   **kwargs) -> Dict:
        """
        Solve with workspace checking - find closest reachable if unreachable.
        
        Args:
            target_pos: [x, y, z] target position in cm
            safety_margin_deg: Safety margin from limits
            num_samples: Number of samples for workspace search
            **kwargs: Additional arguments passed to solve()
            
        Returns:
            Dictionary with solution and metadata
        """
        target = np.array(target_pos)
        
        # Check reachability
        distance = np.linalg.norm(target)
        max_reach = self.fk.a2 + self.fk.a3 + self.fk.a4
        
        if distance <= max_reach:
            # Try normal solve
            result = self.solve(target_pos, safety_margin_deg=safety_margin_deg, **kwargs)
            
            if result['success']:
                result['target_reachable'] = True
                return result
        
        # Target unreachable - find closest reachable
        if self.verbose:
            print(f"Target unreachable (distance: {distance:.2f} > max: {max_reach:.2f})")
            print(f"Finding closest reachable position...")
        
        # Sample configurations to find closest reachable
        best_pos = None
        best_angles = None
        best_distance = float('inf')
        
        bounds_limits = self.joint_limits_rad
        
        for _ in range(num_samples):
            angles = np.random.uniform(
                [lim[0] + 0.1 for lim in bounds_limits],
                [lim[1] - 0.1 for lim in bounds_limits],
                self.num_joints
            )
            
            pos = self.fk.compute_position_rad(angles)
            distance_to_target = np.linalg.norm(target - np.array(pos))
            
            if distance_to_target < best_distance:
                best_distance = distance_to_target
                best_pos = pos
                best_angles = angles
        
        if self.verbose:
            print(f"Closest reachable: ({best_pos[0]:.2f}, {best_pos[1]:.2f}, {best_pos[2]:.2f})")
            print(f"Distance from target: {best_distance:.3f}")
        
        # Solve for the closest reachable position
        result = self.solve(best_pos, initial_guess=best_angles.tolist(),
                           safety_margin_deg=safety_margin_deg, **kwargs)
        
        # Add workspace info
        result['target_reachable'] = False
        result['original_target'] = target.tolist()
        result['closest_reachable'] = best_pos
        result['distance_to_original'] = best_distance
        
        return result
    
    def solve_multiple(self,
                       target_pos: Tuple[float, float, float],
                       num_solutions: int = 4,
                       safety_margin_deg: float = 5.0,
                       **kwargs) -> List[Dict]:
        """
        Find multiple IK solutions.
        
        Args:
            target_pos: [x, y, z] target position in cm
            num_solutions: Number of solutions to find
            safety_margin_deg: Safety margin from limits
            **kwargs: Additional arguments passed to solve()
            
        Returns:
            List of solution dictionaries
        """
        solutions = []
        
        # Different initial guess patterns
        guess_patterns = [
            [np.pi/2, np.pi/2, np.pi/2, np.pi/2],
            [0.0, np.pi/2, np.pi/2, 0.0],
            [np.pi/2, np.pi/4, np.pi/4, np.pi/2],
            [np.pi/4, np.pi/2, np.pi/2, np.pi/4],
            [3*np.pi/4, np.pi/2, np.pi/2, 3*np.pi/4],
            [np.pi/2, 3*np.pi/4, np.pi/4, np.pi/2],
            [np.pi/2, np.pi/4, 3*np.pi/4, np.pi/2],
            [0.0, np.pi/4, np.pi/4, 0.0],
            [np.pi, np.pi/2, np.pi/2, np.pi],
        ]
        
        for guess in guess_patterns[:num_solutions * 2]:
            result = self.solve(
                target_pos,
                initial_guess=guess,
                safety_margin_deg=safety_margin_deg,
                multi_start=False,
                **kwargs
            )
            
            if result['success']:
                # Check if unique
                is_unique = True
                for existing in solutions:
                    if np.allclose(existing['solution'], result['solution'], atol=0.05):
                        is_unique = False
                        break
                
                if is_unique:
                    solutions.append(result)
                    if len(solutions) >= num_solutions:
                        break
        
        return solutions
    
    def get_history(self) -> Dict:
        """Get optimization history."""
        return {
            'q_history': np.array(self._history) if self._history else None,
            'objective_history': np.array(self._objective_history),
            'position_error_history': np.array(self._position_error_history),
        }


if __name__ == "__main__":
    # Quick test
    fk = ForwardKinematics()
    ik = IKSolver(fk, verbose=True)
    
    # Test with a known position
    test_angles = [45, 45, 45, 0]
    target = fk.compute_position(test_angles)
    
    print(f"\nTarget from angles {test_angles}°:")
    print(f"Position: [{target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}]")
    
    result = ik.solve(target)
    
    if result['success']:
        print(f"\nIK Result: {result['solution_deg']}")
        print(f"Position Error: {result['position_error']:.4f} cm")
        print(f"Final Position: {result['final_position']}")
    else:
        print("IK failed!")