"""
Serial connection handling for robot arm
"""

import serial
import time
import threading
from typing import Optional, Callable
from queue import Queue, Empty

from .exceptions import ConnectionError, TimeoutError
from .utils import Logger


class RobotArmConnection:
    """
    Manages serial communication with the robot arm.
    
    Features:
    - Automatic reconnection
    - Command queuing
    - Response parsing
    - Event callbacks
    - Thread-safe operations
    """
    
    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        timeout: float = 2.0,  # Increased default timeout
        auto_connect: bool = True,
        callback: Optional[Callable] = None
    ):
        """
        Initialize connection.
        
        Args:
            port: Serial port (e.g., 'COM3', '/dev/ttyUSB0')
            baudrate: Baud rate (default 115200)
            timeout: Response timeout in seconds
            auto_connect: Connect immediately
            callback: Callback for async messages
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
        
        # Debug flag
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
                # Open serial port
                self.serial = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=0.1
                )
                
                # Give the ESP32 time to be ready (DON'T reset it)
                time.sleep(2)
                
                # Clear any stale data in buffers
                self.serial.reset_input_buffer()
                self.serial.reset_output_buffer()
                
                self.connected = True
                self._running = True
                
                # Start reader thread
                self._reader_thread = threading.Thread(
                    target=self._read_loop,
                    daemon=True
                )
                self._reader_thread.start()
                
                Logger.info(f"Connected to {self.port}")
                return True
                
        except Exception as e:
            raise ConnectionError(f"Failed to connect: {e}")
    
    def disconnect(self):
        """Close serial connection."""
        self._running = False
        with self._lock:
            if self.serial and self.serial.is_open:
                self.serial.close()
                self.connected = False
                Logger.info("Disconnected")
    
    def send_command(self, command: str, wait_response: bool = True) -> Optional[str]:
        """
        Send command and optionally wait for response.
        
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
                Logger.debug(f"Sent: {command}")
        
        if wait_response:
            return self._wait_for_response()
        
        return None
    
    def _wait_for_response(self, timeout: Optional[float] = None) -> str:
        """
        Wait for response with timeout.
        
        Reads ONE complete line from the serial port.
        """
        timeout = timeout or self.timeout
        start_time = time.time()
        
        while time.time() - start_time < timeout:
            try:
                with self._lock:
                    if self.serial and self.serial.in_waiting > 0:
                        # Read one line
                        line = self.serial.readline().decode().strip()
                        if line:
                            if self._debug:
                                Logger.debug(f"Received: {line}")
                            return line
                time.sleep(0.005)
            except Exception as e:
                if self._debug:
                    Logger.error(f"Read error: {e}")
                continue
        
        if self._debug:
            Logger.warning(f"No response within {timeout}s")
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
                    Logger.error(f"Reader error: {e}")
                time.sleep(0.1)
    
    def _handle_response(self, line: str):
        """Process incoming messages."""
        if self._debug:
            Logger.debug(f"Response: {line}")
        
        # Put in queue for waiting commands
        self._response_queue.put(line)
        
        # Also handle callbacks
        if line.startswith('P'):
            if self.callback:
                self.callback('position', line[1:])
        elif line.startswith('S'):
            if self.callback:
                self.callback('status', line[2:])
        elif line.startswith('E'):
            if self.callback:
                self.callback('error', line[2:])
    
    def flush(self):
        """Flush all pending data."""
        with self._lock:
            if self.serial:
                self.serial.reset_input_buffer()
                self.serial.reset_output_buffer()
        
        # Clear queue
        while not self._response_queue.empty():
            try:
                self._response_queue.get_nowait()
            except Empty:
                break
    
    def reconnect(self) -> bool:
        """Attempt to reconnect."""
        self.disconnect()
        time.sleep(1)
        return self.connect()
    
    def is_connected(self) -> bool:
        """Check if connected."""
        return self.connected and self.serial and self.serial.is_open
    
    def __enter__(self):
        self.connect()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()