"""
Sinelo Command Generator
"""

from typing import List, Dict, Optional, Callable


class SineloCommands:
    """
    Generate commands for Sinelo ESP32 firmware.
    """
    JOINT_MAP = {
        'base': 'b',
        'shoulder': 's',
        'elbow': 'e',
        'wrist': 'w',
        'twist': 't',
        'gripper': 'g'
    }
    
    # Reverse map
    LETTER_TO_JOINT = {v: k for k, v in JOINT_MAP.items()}
    
    # Joint order
    JOINT_ORDER = ['base', 'shoulder', 'elbow', 'wrist', 'twist', 'gripper']
    
    @staticmethod
    def move_joint(joint: str, angle: int) -> str:
        """
        Generate command to move a single joint.
        
        Args:
            joint: 'base', 'shoulder', 'elbow', 'wrist', 'twist', 'gripper'
            angle: Target angle (0-180, gripper: 30-80)
            
        Returns:
            Command string (e.g., 'b90')
        """
        if joint not in SineloCommands.JOINT_MAP:
            raise ValueError(f"Invalid joint: {joint}")
        
        letter = SineloCommands.JOINT_MAP[joint]
        return f"{letter}{angle}"
    
    @staticmethod
    def move_joints(targets: Dict[str, int]) -> str:
        """
        Generate command to move multiple joints.
        
        Args:
            targets: {joint: angle}
            
        Returns:
            Command string (e.g., 'b90,s45')
        """
        parts = []
        for joint, angle in targets.items():
            if joint not in SineloCommands.JOINT_MAP:
                raise ValueError(f"Invalid joint: {joint}")
            letter = SineloCommands.JOINT_MAP[joint]
            parts.append(f"{letter}{angle}")
        return ','.join(parts)
    
    @staticmethod
    def move_all(angles: List[int]) -> str:
        """
        Generate command to move all joints.
        
        Args:
            angles: [base, shoulder, elbow, wrist, twist, gripper]
            
        Returns:
            Command string (e.g., 'b90,s45,e30,w0,t90,g60')
        """
        if len(angles) != 6:
            raise ValueError("Must provide exactly 6 angles")
        
        parts = []
        for letter, angle in zip(SineloCommands.JOINT_MAP.values(), angles):
            parts.append(f"{letter}{angle}")
        return ','.join(parts)
    
    @staticmethod
    def set_speed(speed: int) -> str:
        """Generate speed command."""
        speed = max(5, min(200, speed))
        return f"v{speed}"
    
    @staticmethod
    def home() -> str:
        """Generate home command."""
        return 'h'
    
    @staticmethod
    def stop(emergency: bool = False) -> str:
        """Generate stop command."""
        return 'e' if emergency else 's'
    
    @staticmethod
    def reset() -> str:
        """Generate reset command."""
        return 'r'
    
    @staticmethod
    def get_positions() -> str:
        """Generate get positions command."""
        return 'x'
    
    @staticmethod
    def get_status() -> str:
        """Generate get status command."""
        return 'status'