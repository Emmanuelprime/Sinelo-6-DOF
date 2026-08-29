"""
Sinelo Runtime - Main Controller
Complete runtime for Sinelo 6-DOF Robot Arm

Author: Emmanuel Prime <emmanuelprime2@gmail.com>
"""

import time
import threading
from typing import Optional, Callable, Dict, List, Any
from queue import PriorityQueue

from .connection import SineloConnection
from .commands import SineloCommands
from .state import SineloState, ArmState
from .events import SineloEvents
from .exceptions import CommandError, SafetyError, TimeoutError, ConnectionError


class SineloRuntime:
    """
    Main runtime for Sinelo robot arm.
    
    Features:
    - Continuous connection management
    - Non-blocking command execution
    - Real-time state tracking
    - Event-driven architecture
    - Priority command queue
    - Safety monitoring
    
    Usage:
        runtime = SineloRuntime(port='COM19')
        runtime.start()
        
        # Move arm
        runtime.move_joint('base', 90)
        runtime.move_all([45, 90, 180, 0, 90, 60])
        
        # Get state
        state = runtime.get_state()
        
        # Events
        runtime.on('position_update', lambda p: print(f"Positions: {p}"))
        
        runtime.stop()
    """
    
    # Command priorities
    PRIORITY_CRITICAL = 0   # Emergency stop
    PRIORITY_HIGH = 1       # Important commands
    PRIORITY_NORMAL = 2     # Regular commands
    PRIORITY_LOW = 3        # Background commands
    
    def __init__(self, port: str = 'COM19', baudrate: int = 115200):
        """
        Initialize Sinelo runtime.
        
        Args:
            port: Serial port
            baudrate: Baud rate
        """
        self.port = port
        self.baudrate = baudrate
        
        # Connection
        self.conn = None
        
        # State
        self.state = SineloState()
        self._state_lock = threading.Lock()
        
        # Events
        self.events = SineloEvents()
        
        # Command queue (priority queue)
        self._command_queue = PriorityQueue()
        self._executing = False
        self._current_command = None
        
        # Runtime control
        self._running = False
        self._threads = []
        self._heartbeat_interval = 1.0
        self._last_heartbeat = time.time()
        
        # Debug
        self._debug = False
    
    # ============================================================
    #  LIFECYCLE MANAGEMENT
    # ============================================================
    
    def start(self):
        """Start the runtime."""
        if self._running:
            return
        
        print("Starting Sinelo Runtime...")
        self._running = True
        
        # Connect
        self._connect()
        
        # Start background threads
        self._start_thread(self._command_executor, "CommandExecutor")
        self._start_thread(self._state_updater, "StateUpdater")
        self._start_thread(self._heartbeat, "Heartbeat")
        
        self.events.emit('runtime_started')
        print("Sinelo Runtime started")
    
    def stop(self):
        """Stop the runtime."""
        print("Stopping Sinelo Runtime...")
        self._running = False
        
        # Wait for threads
        for thread in self._threads:
            if thread.is_alive():
                thread.join(timeout=2.0)
        
        # Disconnect
        if self.conn:
            self.conn.disconnect()
        
        self.events.emit('runtime_stopped')
        print("Sinelo Runtime stopped")
    
    def restart(self):
        """Restart the runtime."""
        self.stop()
        time.sleep(1)
        self.start()
    
    def _connect(self):
        """Establish connection to ESP32."""
        self.conn = SineloConnection(
            port=self.port,
            baudrate=self.baudrate,
            auto_connect=True,
            callback=self._handle_connection_event
        )
        self.conn.set_debug(self._debug)
        
        # Update state
        with self._state_lock:
            self.state.connected = True
        
        self.events.emit('connected', {'port': self.port})
    
    def _start_thread(self, target, name):
        """Start a background thread."""
        thread = threading.Thread(target=target, name=name, daemon=True)
        thread.start()
        self._threads.append(thread)
    
    # ============================================================
    #  BACKGROUND THREADS
    # ============================================================
    
    def _command_executor(self):
        """Execute commands from queue."""
        while self._running:
            try:
                # Get next command (blocking with timeout)
                try:
                    priority, cmd_data = self._command_queue.get(timeout=0.1)
                except:
                    continue
                
                command, callback, timeout = cmd_data
                
                if not self.conn or not self.conn.is_connected():
                    self.events.emit('error', {'type': 'connection_lost'})
                    if callback:
                        callback(False, 'Connection lost')
                    continue
                
                self._executing = True
                self._current_command = command
                
                try:
                    # Send command
                    self.conn.send_command(command, wait_response=False)
                    
                    # Wait for completion if callback expects it
                    if callback:
                        # Wait for command completion with timeout
                        start = time.time()
                        while time.time() - start < timeout:
                            # Check for completion events
                            # This is handled via event system
                            time.sleep(0.1)
                        
                        callback(True, 'Command sent')
                    
                    self.events.emit('command_executed', {
                        'command': command,
                        'success': True
                    })
                    
                except Exception as e:
                    self.events.emit('command_failed', {
                        'command': command,
                        'error': str(e)
                    })
                    if callback:
                        callback(False, str(e))
                
                self._executing = False
                self._current_command = None
                
            except Exception as e:
                if self._debug:
                    print(f"[Sinelo] Command executor error: {e}")
                time.sleep(0.1)
    
    def _state_updater(self):
        """Update state from connection."""
        while self._running:
            try:
                if self.conn and self.conn.is_connected():
                    # State is updated via connection callbacks
                    # Just copy state from connection
                    with self._state_lock:
                        self.state = self.conn.state
                else:
                    time.sleep(0.5)
                    continue
                
                time.sleep(0.05)  # 20Hz
                
            except Exception as e:
                if self._debug:
                    print(f"[Sinelo] State updater error: {e}")
                time.sleep(0.5)
    
    def _heartbeat(self):
        """Send periodic heartbeat."""
        while self._running:
            time.sleep(self._heartbeat_interval)
            
            uptime = int(time.time() - self._last_heartbeat)
            self._last_heartbeat = time.time()
            
            with self._state_lock:
                self.state.uptime = uptime
                self.state.queue_size = self._command_queue.qsize()
            
            self.events.emit('heartbeat', {
                'uptime': uptime,
                'connected': self.state.connected,
                'queue_size': self.state.queue_size,
                'state': self.state.arm_state.name
            })
    
    # ============================================================
    #  EVENT HANDLING
    # ============================================================
    
    def _handle_connection_event(self, event_type: str, data: str):
        """Handle events from connection."""
        if event_type == 'position':
            # Position update
            self.events.emit('position_update', data)
            
        elif event_type == 'status':
            self.events.emit('status_update', data)
            
        elif event_type == 'error':
            self.events.emit('error', {'message': data})
            
        elif event_type == 'move_started':
            self.events.emit('move_started')
            
        elif event_type == 'move_complete':
            self.events.emit('move_complete')
    
    def on(self, event_type: str, handler: Callable):
        """Register event handler."""
        self.events.on(event_type, handler)
    
    def off(self, event_type: str, handler: Callable = None):
        """Remove event handler."""
        self.events.off(event_type, handler)
    
    # ============================================================
    #  PUBLIC API - COMMANDS
    # ============================================================
    
    def move_joint(self, joint: str, angle: int, speed: Optional[int] = None,
                   callback: Optional[Callable] = None):
        """
        Move a single joint.
        
        Args:
            joint: 'base', 'shoulder', 'elbow', 'wrist', 'twist', 'gripper'
            angle: Target angle (0-180, gripper: 30-80)
            speed: Speed override (5-200)
            callback: Called when command completes
        """
        self._check_state()
        
        if speed:
            self.set_speed(speed)
        
        cmd = SineloCommands.move_joint(joint, angle)
        self._queue_command(cmd, callback)
    
    def move_joints(self, targets: Dict[str, int], speed: Optional[int] = None,
                    callback: Optional[Callable] = None):
        """
        Move multiple joints.
        
        Args:
            targets: {joint_name: angle}
            speed: Speed override
            callback: Called when command completes
        """
        self._check_state()
        
        if speed:
            self.set_speed(speed)
        
        cmd = SineloCommands.move_joints(targets)
        self._queue_command(cmd, callback)
    
    def move_all(self, angles: List[int], speed: Optional[int] = None,
                 callback: Optional[Callable] = None):
        """
        Move all joints with interpolation.
        
        Args:
            angles: [base, shoulder, elbow, wrist, twist, gripper]
            speed: Speed override
            callback: Called when command completes
        """
        self._check_state()
        
        if len(angles) != 6:
            raise ValueError("Must provide exactly 6 angles")
        
        if speed:
            self.set_speed(speed)
        
        cmd = SineloCommands.move_all(angles)
        self._queue_command(cmd, callback)
    
    def home(self, callback: Optional[Callable] = None):
        """Home all joints."""
        self._check_state()
        cmd = SineloCommands.home()
        self._queue_command(cmd, callback, priority=self.PRIORITY_HIGH)
    
    def stop_movement(self, emergency: bool = False, callback: Optional[Callable] = None):
        """Stop movement."""
        cmd = SineloCommands.stop(emergency)
        self._queue_command(cmd, callback, priority=self.PRIORITY_CRITICAL)
        
        if emergency:
            self.events.emit('estop_triggered')
    
    def reset(self, callback: Optional[Callable] = None):
        """Reset from error state."""
        cmd = SineloCommands.reset()
        self._queue_command(cmd, callback, priority=self.PRIORITY_HIGH)
        self.events.emit('reset')
    
    def set_speed(self, speed: int, callback: Optional[Callable] = None):
        """Set movement speed (5-200 ms/step)."""
        cmd = SineloCommands.set_speed(speed)
        self._queue_command(cmd, callback, priority=self.PRIORITY_LOW)
    
    def get_positions(self) -> List[int]:
        """Get current joint positions."""
        self._check_state()
        cmd = SineloCommands.get_positions()
        
        try:
            response = self.conn.send_command(cmd, wait_response=True)
            if response and response.startswith('P'):
                parts = response[1:].split(',')
                if len(parts) == 6:
                    return [int(p) for p in parts]
        except Exception as e:
            if self._debug:
                print(f"[Sinelo] Error getting positions: {e}")
        
        return self.state.positions
    
    def get_state(self) -> Dict[str, Any]:
        """Get full system state."""
        with self._state_lock:
            return self.state.to_dict()
    
    # ============================================================
    #  WAIT FOR COMPLETION
    # ============================================================
    
    def _wait_for_completion(self, timeout=30.0):
        """
        Wait for the current movement to complete.
        
        This reads the response queue and waits for either:
        - MOVE_COMPLETE (for regular moves)
        - HOMING_COMPLETE (for homing)
        - IDLE state (movement done)
        """
        if not self.conn:
            raise ConnectionError("Not connected to hardware")
        
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            try:
                # Check for responses from the connection
                if hasattr(self.conn, '_response_queue'):
                    try:
                        response = self.conn._response_queue.get(timeout=0.1)
                        if self._debug:
                            print(f"[Sinelo] Wait checking: {response}")
                        
                        # Check if movement complete (regular move)
                        if 'MOVE_COMPLETE' in response:
                            return True
                        
                        # Check if homing complete
                        if 'HOMING_COMPLETE' in response:
                            return True
                        
                        # Check if IDLE (movement done)
                        if 'IDLE' in response and 'S,IDLE' in response:
                            # If we were in a moving state, movement is done
                            if self.state.is_moving:
                                self.state.is_moving = False
                                return True
                        
                        # Check for errors
                        if response.startswith('E,'):
                            raise CommandError(f"Error during movement: {response}")
                        
                        # Check for E-stop
                        if 'EMERGENCY_STOP' in response or 'ESTOP' in response:
                            raise SafetyError("Emergency stop triggered")
                            
                    except:  # Queue empty
                        pass
                
                # Try direct read
                if self.conn and self.conn.serial:
                    with self.conn._lock:
                        if self.conn.serial.in_waiting > 0:
                            line = self.conn.serial.readline().decode().strip()
                            if line:
                                if self._debug:
                                    print(f"[Sinelo] Wait checking (direct): {line}")
                                
                                if 'MOVE_COMPLETE' in line:
                                    return True
                                if 'HOMING_COMPLETE' in line:
                                    return True
                                if 'IDLE' in line and 'S,IDLE' in line:
                                    if self.state.is_moving:
                                        self.state.is_moving = False
                                        return True
                
                # Small delay to prevent CPU spin
                time.sleep(0.01)
                
            except Exception as e:
                if self._debug:
                    print(f"[Sinelo] Wait error: {e}")
                continue
        
        raise TimeoutError(f"Movement did not complete within {timeout}s")
    
    # ============================================================
    #  INTERNAL HELPERS
    # ============================================================
    
    def _check_state(self):
        """Check if runtime is ready."""
        if not self._running:
            raise RuntimeError("Runtime not started")
        
        if not self.conn or not self.conn.is_connected():
            raise ConnectionError("Not connected to hardware")
        
        if self.state.is_estopped:
            raise SafetyError("System in emergency stop state")
    
    def _queue_command(self, command: str, callback: Optional[Callable] = None,
                       priority: int = PRIORITY_NORMAL, timeout: float = 30.0):
        """Queue a command for execution."""
        self.events.emit('command_queued', {'command': command})
        
        # Put in priority queue
        self._command_queue.put((priority, (command, callback, timeout)))
    
    def set_debug(self, enabled: bool = True):
        """Enable debug output."""
        self._debug = enabled
        if self.conn:
            self.conn.set_debug(enabled)
    
    # ============================================================
    #  CONTEXT MANAGER
    # ============================================================
    
    def __enter__(self):
        self.start()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.stop()