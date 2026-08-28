"""
Utility functions for robot arm communication
"""

import time
import logging
from typing import Optional, List


class Logger:
    """Simple logging utility."""
    
    _enabled = True
    _level = logging.INFO
    
    @classmethod
    def set_level(cls, level: int):
        cls._level = level
    
    @classmethod
    def enable(cls):
        cls._enabled = True
    
    @classmethod
    def disable(cls):
        cls._enabled = False
    
    @classmethod
    def debug(cls, msg: str):
        if cls._enabled and cls._level <= logging.DEBUG:
            print(f"[DEBUG] {msg}")
    
    @classmethod
    def info(cls, msg: str):
        if cls._enabled and cls._level <= logging.INFO:
            print(f"[INFO] {msg}")
    
    @classmethod
    def warning(cls, msg: str):
        if cls._enabled and cls._level <= logging.WARNING:
            print(f"[WARNING] {msg}")
    
    @classmethod
    def error(cls, msg: str):
        if cls._enabled and cls._level <= logging.ERROR:
            print(f"[ERROR] {msg}")


class Position:
    """Utility for position calculations."""
    
    @staticmethod
    def clamp(angle: int, min_angle: int = 0, max_angle: int = 180) -> int:
        """Clamp angle to valid range."""
        return max(min_angle, min(max_angle, angle))
    
    @staticmethod
    def interpolate(start: int, end: int, progress: float) -> int:
        """Linear interpolation between angles."""
        return int(start + (end - start) * progress)
    
    @staticmethod
    def normalize(angle: int) -> int:
        """Normalize angle to 0-180 range."""
        return angle % 181


def parse_angles(angle_str: str) -> List[int]:
    """
    Parse angle string from firmware.
    
    Args:
        angle_str: Comma-separated angles
        
    Returns:
        List of 6 integers
    """
    parts = angle_str.split(',')
    if len(parts) == 6:
        return [int(p) for p in parts]
    return []