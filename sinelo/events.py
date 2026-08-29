"""
Sinelo Event System
"""

from typing import Dict, List, Callable, Any
import threading


class SineloEvents:
    """
    Event system for Sinelo runtime.
    
    Events:
        - connected: Connection established
        - disconnected: Connection lost
        - position_update: New joint positions received
        - status_update: System status received
        - move_started: Movement started
        - move_complete: Movement completed
        - error: Error occurred
        - estop: Emergency stop triggered
        - estop_released: Emergency stop released
        - state_change: State changed
        - heartbeat: Periodic heartbeat
        - command_queued: Command added to queue
        - command_executed: Command executed
    """
    
    def __init__(self):
        self._handlers: Dict[str, List[Callable]] = {}
        self._lock = threading.Lock()
    
    def on(self, event_type: str, handler: Callable):
        """Register an event handler."""
        with self._lock:
            if event_type not in self._handlers:
                self._handlers[event_type] = []
            self._handlers[event_type].append(handler)
    
    def off(self, event_type: str, handler: Callable = None):
        """Remove an event handler."""
        with self._lock:
            if event_type not in self._handlers:
                return
            if handler is None:
                self._handlers[event_type] = []
            else:
                self._handlers[event_type] = [
                    h for h in self._handlers[event_type] if h != handler
                ]
    
    def emit(self, event_type: str, data: Any = None):
        """Emit an event."""
        with self._lock:
            handlers = self._handlers.get(event_type, [])
        
        for handler in handlers:
            try:
                if data is not None:
                    handler(data)
                else:
                    handler()
            except Exception as e:
                print(f"[Sinelo] Event handler error: {e}")
    
    def clear(self):
        """Clear all event handlers."""
        with self._lock:
            self._handlers.clear()