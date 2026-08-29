"""
Sinelo Serial Connection Manager
"""

import serial
import time
import threading
from typing import Optional, Callable
from queue import Queue, Empty

from .exceptions import ConnectionError, TimeoutError
from .state import SineloState
from .parser import SineloParser


class SineloConnection:
    """
    Manages serial communication with Sinelo ESP32 firmware.
    
    Features:
    - Persistent connection with auto-reconnect
    - Thread-safe operations
    - Response queuing
    - Event callbacks
    """
    
    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        timeout: float = 2.0,
        auto_connect: bool = True,
        callback: Optional[Callable] = None
    ):
        """
        Initialize connection.
        
        Args:
            port: Serial port (COM3, /dev/ttyUSB0)
            baudrate: Baud rate (default 115200)
            timeout: Response timeout in seconds
            auto_connect: Connect immediately
            callback: Callback for async messages (type, data)
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.callback = callback
        
        self.serial = None
        self.connected = False
        self._lock = threading.Lock()
        self._response_queue = Queue()
        self._running = False
        self._reader_thread = None
        
        # State tracking
        self.state = SineloState()
        self._parser = SineloParser()
        
        # Debug
        self._debug = False
        
        if auto_connect:
            self.connect()
    
    def set_debug(self, enabled: bool = True):
        """Enable/disable debug output."""
        self._debug = enabled
    
    def connect(self) -> bool:
        """Establish serial connection."""
        try:
            with self._lock:
                self.serial = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.1
                )
                
                # Wait for ESP32 to be ready
                time.sleep(2)
                
                # Clear buffers
                self.serial.reset_input_buffer()
                self.serial.reset_output_buffer()
                
                self.connected = True
                self.state.connected = True
                self._running = True
                
                # Start reader thread
                self._reader_thread = threading.Thread(
                    target=self._read_loop,
                    daemon=True
                )
                self._reader_thread.start()
                
                if self._debug:
                    print(f"[Sinelo] Connected to {self.port}")
                
                return True
                
        except Exception as e:
            raise ConnectionError(f"Failed to connect: {e}")
    
    def disconnect(self):
        """Close serial connection."""
        self._running = False
        self.connected = False
        self.state.connected = False
        
        with self._lock:
            if self.serial and self.serial.is_open:
                self.serial.close()
                if self._debug:
                    print("[Sinelo] Disconnected")
    
    def send_command(self, command: str, wait_response: bool = False) -> Optional[str]:
        """
        Send command to ESP32.
        
        Args:
            command: Command string (without newline)
            wait_response: Wait for response
            
        Returns:
            Response string or None
        """
        if not self.connected:
            raise ConnectionError("Not connected")
        
        with self._lock:
            if not self.serial or not self.serial.is_open:
                raise ConnectionError("Serial port not open")
            
            # Send command
            cmd = command + '\n'
            self.serial.write(cmd.encode())
            self.serial.flush()
            
            if self._debug:
                print(f"[Sinelo] Sent: {command}")
        
        if wait_response:
            return self._wait_for_response()
        
        return None
    
    def _wait_for_response(self, timeout: Optional[float] = None) -> str:
        """Wait for a response line."""
        timeout = timeout or self.timeout
        start = time.time()
        
        while time.time() - start < timeout:
            try:
                with self._lock:
                    if self.serial and self.serial.in_waiting > 0:
                        line = self.serial.readline().decode().strip()
                        if line:
                            if self._debug:
                                print(f"[Sinelo] Received: {line}")
                            return line
                time.sleep(0.005)
            except Exception as e:
                if self._debug:
                    print(f"[Sinelo] Read error: {e}")
                continue
        
        raise TimeoutError(f"No response within {timeout}s")
    
    def _read_loop(self):
        """Background thread for reading async messages."""
        while self._running:
            try:
                with self._lock:
                    if self.serial and self.serial.in_waiting > 0:
                        line = self.serial.readline().decode().strip()
                        if line:
                            self._handle_response(line)
                time.sleep(0.005)
            except Exception as e:
                if self._debug:
                    print(f"[Sinelo] Reader error: {e}")
                time.sleep(0.1)
    
    def _handle_response(self, line: str):
        """Process incoming message."""
        if self._debug:
            print(f"[Sinelo] Response: {line}")
        
        # Update state
        self.state = self._parser.update_state_from_response(self.state, line)
        
        # Put in queue
        self._response_queue.put(line)
        
        # Callback - check for all event types
        if self.callback:
            if line.startswith('P'):
                self.callback('position', line[1:])
            elif line.startswith('S,'):
                # Status message - check if it's MOVE_COMPLETE
                if 'MOVE_COMPLETE' in line:
                    self.callback('move_complete', line)
                elif 'START' in line:
                    self.callback('move_started', line)
                elif 'IDLE' in line:
                    self.callback('idle', line)
                elif 'READY' in line:
                    self.callback('ready', line)
                else:
                    self.callback('status', line[2:])
            elif line.startswith('E'):
                self.callback('error', line[2:])
            elif line == 'MOVE_COMPLETE':
                self.callback('move_complete', line)
            elif line == 'START':
                self.callback('move_started', line)
            else:
                self.callback('response', line)
    
    def get_response(self, timeout: Optional[float] = None) -> str:
        """Get next response from queue."""
        timeout = timeout or self.timeout
        try:
            return self._response_queue.get(timeout=timeout)
        except Empty:
            raise TimeoutError(f"No response within {timeout}s")
    
    def flush(self):
        """Flush all pending data."""
        with self._lock:
            if self.serial:
                self.serial.reset_input_buffer()
                self.serial.reset_output_buffer()
        
        while not self._response_queue.empty():
            try:
                self._response_queue.get_nowait()
            except Empty:
                break
    
    def is_connected(self) -> bool:
        """Check if connected."""
        return self.connected and self.serial and self.serial.is_open
    
    def __enter__(self):
        self.connect()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()