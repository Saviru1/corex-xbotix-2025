import serial
import time
import pygame
import math
import sys
from pygame.locals import *

class LineFollowerVisualization:
    def __init__(self, port='COM16', baudrate=115200, timeout=1):
        # Initialize Pygame
        pygame.init()
        self.width, self.height = 1000, 700
        self.screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("Line Following Robot Visualization")
        
        # Colors
        self.WHITE = (255, 255, 255)
        self.BLACK = (0, 0, 0)
        self.RED = (255, 0, 0)
        self.GREEN = (0, 255, 0)
        self.BLUE = (0, 0, 255)
        self.GRAY = (200, 200, 200)
        self.YELLOW = (255, 255, 0)
        self.LIGHT_BLUE = (173, 216, 230)
        
        # Font
        self.font = pygame.font.SysFont('Arial', 16)
        self.title_font = pygame.font.SysFont('Arial', 24, bold=True)
        
        # Robot state
        self.robot_x = self.width // 2
        self.robot_y = self.height // 2
        self.robot_angle = 0
        self.robot_size = 30
        
        # Sensor data
        self.sensor_values = [0] * 10
        self.sensor_colors = [0] * 10  # 0 = white, 1 = black
        self.sensor_positions = []
        
        # Motor data
        self.left_speed = 0
        self.right_speed = 0
        self.base_speed = 110
        
        # PID data
        self.error = 0
        self.integral_error = 0
        self.derivative = 0
        self.correction = 0
        
        # Line representation
        self.line_path = []
        self.max_path_length = 200
        
        # Serial connection
        self.serial_port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.arduino = None
        self.connected = False
        
        # Connect to Arduino
        self.connect_arduino()
        
    def connect_arduino(self):
        """Connect to Arduino via serial"""
        try:
            self.arduino = serial.Serial(port=self.serial_port, baudrate=self.baudrate, timeout=self.timeout)
            print(f"Connected to Arduino on {self.serial_port} at {self.baudrate} baud")
            time.sleep(2)  # Give Arduino time to reset
            self.connected = True
        except serial.SerialException as e:
            print(f"Error connecting to Arduino: {e}")
            print("Running in simulation mode (no real-time data)")
            self.connected = False
    
    def parse_serial_data(self, data):
        """Parse serial data from Arduino and update visualization state"""
        try:
            # Example data format: "_ _ B B B B B _ _ _ E=12.34 I=5.67 D=1.23 C=8.90 L=100 R=120"
            if "E=" in data and "L=" in data and "R=" in data:
                # Extract sensor data (first 10 characters represent sensors)
                sensor_part = data.split(" E=")[0]
                sensor_readings = sensor_part.split()
                
                if len(sensor_readings) >= 10:
                    for i in range(10):
                        if sensor_readings[i] == "B":
                            self.sensor_colors[i] = 1
                        else:
                            self.sensor_colors[i] = 0
                
                # Extract numerical values
                parts = data.split()
                for part in parts:
                    if part.startswith("E="):
                        self.error = float(part[2:])
                    elif part.startswith("I="):
                        self.integral_error = float(part[2:])
                    elif part.startswith("D="):
                        self.derivative = float(part[2:])
                    elif part.startswith("C="):
                        self.correction = float(part[2:])
                    elif part.startswith("L="):
                        self.left_speed = float(part[2:])
                    elif part.startswith("R="):
                        self.right_speed = float(part[2:])
                
                # Update robot position based on motor speeds
                self.update_robot_position()
                
        except (ValueError, IndexError) as e:
            print(f"Error parsing data: {e}")
    
    def update_robot_position(self):
        """Update robot position based on motor speeds"""
        # Calculate movement based on differential drive
        avg_speed = (self.left_speed + self.right_speed) / 2
        rotation = (self.right_speed - self.left_speed) / (2 * self.robot_size)
        
        # Update angle
        self.robot_angle += rotation * 0.1
        
        # Update position
        self.robot_x += avg_speed * 0.1 * math.cos(self.robot_angle)
        self.robot_y += avg_speed * 0.1 * math.sin(self.robot_angle)
        
        # Keep robot within bounds
        self.robot_x = max(self.robot_size, min(self.width - self.robot_size, self.robot_x))
        self.robot_y = max(self.robot_size, min(self.height - self.robot_size, self.robot_y))
        
        # Add to path
        self.line_path.append((int(self.robot_x), int(self.robot_y)))
        if len(self.line_path) > self.max_path_length:
            self.line_path.pop(0)
    
    def draw_robot(self):
        """Draw the robot with sensors"""
        # Draw robot body
        pygame.draw.circle(self.screen, self.LIGHT_BLUE, (int(self.robot_x), int(self.robot_y)), self.robot_size)
        pygame.draw.circle(self.screen, self.BLUE, (int(self.robot_x), int(self.robot_y)), self.robot_size, 2)
        
        # Draw direction indicator
        end_x = self.robot_x + math.cos(self.robot_angle) * self.robot_size * 0.8
        end_y = self.robot_y + math.sin(self.robot_angle) * self.robot_size * 0.8
        pygame.draw.line(self.screen, self.RED, 
                        (int(self.robot_x), int(self.robot_y)), 
                        (int(end_x), int(end_y)), 3)
        
        # Calculate sensor positions around the robot
        self.sensor_positions = []
        for i in range(10):
            angle = self.robot_angle + (i - 4.5) * 0.3  # Spread sensors in front
            sensor_x = self.robot_x + math.cos(angle) * (self.robot_size - 5)
            sensor_y = self.robot_y + math.sin(angle) * (self.robot_size - 5)
            self.sensor_positions.append((sensor_x, sensor_y))
            
            # Draw sensor
            color = self.BLACK if self.sensor_colors[i] == 1 else self.WHITE
            pygame.draw.circle(self.screen, color, (int(sensor_x), int(sensor_y)), 8)
            pygame.draw.circle(self.screen, self.BLACK, (int(sensor_x), int(sensor_y)), 8, 1)
    
    def draw_path(self):
        """Draw the path the robot has taken"""
        if len(self.line_path) > 1:
            pygame.draw.lines(self.screen, self.GREEN, False, self.line_path, 2)
    
    def draw_sensor_display(self):
        """Draw sensor status display"""
        # Sensor display background
        sensor_display_rect = pygame.Rect(20, 20, 200, 250)
        pygame.draw.rect(self.screen, self.WHITE, sensor_display_rect)
        pygame.draw.rect(self.screen, self.BLACK, sensor_display_rect, 2)
        
        # Title
        title = self.title_font.render("SENSOR STATUS", True, self.BLACK)
        self.screen.blit(title, (30, 25))
        
        # Draw sensor indicators
        for i in range(10):
            y_pos = 60 + i * 20
            color = self.BLACK if self.sensor_colors[i] == 1 else self.WHITE
            pygame.draw.rect(self.screen, color, (30, y_pos, 15, 15))
            pygame.draw.rect(self.screen, self.BLACK, (30, y_pos, 15, 15), 1)
            
            sensor_text = self.font.render(f"Sensor {i}: {'BLACK' if self.sensor_colors[i] == 1 else 'WHITE'}", True, self.BLACK)
            self.screen.blit(sensor_text, (55, y_pos))
    
    def draw_motor_display(self):
        """Draw motor speed display"""
        # Motor display background
        motor_display_rect = pygame.Rect(self.width - 220, 20, 200, 150)
        pygame.draw.rect(self.screen, self.WHITE, motor_display_rect)
        pygame.draw.rect(self.screen, self.BLACK, motor_display_rect, 2)
        
        # Title
        title = self.title_font.render("MOTOR SPEEDS", True, self.BLACK)
        self.screen.blit(title, (self.width - 210, 25))
        
        # Left motor
        left_text = self.font.render(f"Left: {self.left_speed:.1f}", True, self.BLUE)
        self.screen.blit(left_text, (self.width - 210, 60))
        
        # Right motor
        right_text = self.font.render(f"Right: {self.right_speed:.1f}", True, self.BLUE)
        self.screen.blit(right_text, (self.width - 210, 85))
        
        # Base speed
        base_text = self.font.render(f"Base: {self.base_speed}", True, self.BLACK)
        self.screen.blit(base_text, (self.width - 210, 110))
    
    def draw_pid_display(self):
        """Draw PID values display"""
        # PID display background
        pid_display_rect = pygame.Rect(self.width - 220, 180, 200, 150)
        pygame.draw.rect(self.screen, self.WHITE, pid_display_rect)
        pygame.draw.rect(self.screen, self.BLACK, pid_display_rect, 2)
        
        # Title
        title = self.title_font.render("PID VALUES", True, self.BLACK)
        self.screen.blit(title, (self.width - 210, 185))
        
        # PID values
        error_text = self.font.render(f"Error: {self.error:.2f}", True, self.RED)
        self.screen.blit(error_text, (self.width - 210, 220))
        
        integral_text = self.font.render(f"Integral: {self.integral_error:.2f}", True, self.RED)
        self.screen.blit(integral_text, (self.width - 210, 245))
        
        derivative_text = self.font.render(f"Derivative: {self.derivative:.2f}", True, self.RED)
        self.screen.blit(derivative_text, (self.width - 210, 270))
        
        correction_text = self.font.render(f"Correction: {self.correction:.2f}", True, self.RED)
        self.screen.blit(correction_text, (self.width - 210, 295))
    
    def draw_status_display(self):
        """Draw connection status"""
        status_rect = pygame.Rect(20, self.height - 60, 300, 40)
        pygame.draw.rect(self.screen, self.WHITE, status_rect)
        pygame.draw.rect(self.screen, self.BLACK, status_rect, 2)
        
        status_color = self.GREEN if self.connected else self.RED
        status_text = "CONNECTED" if self.connected else "DISCONNECTED (Simulation Mode)"
        status = self.font.render(f"Status: {status_text}", True, status_color)
        self.screen.blit(status, (30, self.height - 45))
    
    def read_serial_data(self):
        """Read and process serial data from Arduino"""
        if self.connected and self.arduino and self.arduino.in_waiting > 0:
            try:
                data = self.arduino.readline().decode('utf-8').rstrip()
                if data:
                    self.parse_serial_data(data)
                    print(f"Arduino: {data}")  # Optional: print to console
            except Exception as e:
                print(f"Error reading serial data: {e}")
    
    def run(self):
        """Main visualization loop"""
        clock = pygame.time.Clock()
        running = True
        
        while running:
            for event in pygame.event.get():
                if event.type == QUIT:
                    running = False
                elif event.type == KEYDOWN:
                    if event.key == K_ESCAPE:
                        running = False
                    # Manual control keys
                    elif event.key == K_UP:
                        self.left_speed = self.base_speed
                        self.right_speed = self.base_speed
                    elif event.key == K_DOWN:
                        self.left_speed = -self.base_speed
                        self.right_speed = -self.base_speed
                    elif event.key == K_LEFT:
                        self.left_speed = -self.base_speed
                        self.right_speed = self.base_speed
                    elif event.key == K_RIGHT:
                        self.left_speed = self.base_speed
                        self.right_speed = -self.base_speed
                    elif event.key == K_SPACE:
                        self.left_speed = 0
                        self.right_speed = 0
            
            # Read serial data
            self.read_serial_data()
            
            # Update robot position (for simulation)
            if not self.connected:
                self.update_robot_position()
            
            # Clear screen
            self.screen.fill(self.GRAY)
            
            # Draw everything
            self.draw_path()
            self.draw_robot()
            self.draw_sensor_display()
            self.draw_motor_display()
            self.draw_pid_display()
            self.draw_status_display()
            
            # Update display
            pygame.display.flip()
            clock.tick(60)  # 60 FPS
        
        # Clean up
        if self.connected and self.arduino:
            self.arduino.close()
        pygame.quit()
        sys.exit()

def list_serial_ports():
    """List available serial ports"""
    import serial.tools.list_ports
    ports = serial.tools.list_ports.comports()
    print("Available serial ports:")
    for port in ports:
        print(f"  {port.device} - {port.description}")

if __name__ == "__main__":
    # List available ports
    list_serial_ports()
    
    # Configure these parameters according to your setup
    PORT = 'COM16'  # Change this to your Arduino port
    BAUDRATE = 115200  # Must match Arduino baudrate
    
    # Create and run visualization
    viz = LineFollowerVisualization(port=PORT, baudrate=BAUDRATE)
    viz.run()