import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Rectangle, Circle
import numpy as np
import random
import time

class LineFollowerVisualizer:
    def __init__(self):
        self.fig, (self.ax1, self.ax2) = plt.subplots(1, 2, figsize=(12, 6))
        self.setup_plots()
        
        # Robot state
        self.robot_pos = [0, 0]
        self.robot_angle = 0
        self.sensor_values = [0] * 10
        self.sensor_colors = ['white'] * 10
        self.line_position = 0
        self.left_speed = 0
        self.right_speed = 0
        self.error = 0
        self.correction = 0
        
        # Track visualization
        self.track_points = []
        self.robot_trail = []
        
        # Create simulated track
        self.create_track()
        
    def setup_plots(self):
        # Left plot: Sensor visualization
        self.ax1.set_xlim(-1, 12)
        self.ax1.set_ylim(-2, 3)
        self.ax1.set_aspect('equal')
        self.ax1.set_title('Line Follower Robot - Sensor View')
        self.ax1.grid(True, alpha=0.3)
        
        # Right plot: Robot movement and track
        self.ax2.set_xlim(-5, 15)
        self.ax2.set_ylim(-5, 15)
        self.ax2.set_aspect('equal')
        self.ax2.set_title('Robot Movement Tracking')
        self.ax2.grid(True, alpha=0.3)
        
        # Sensor rectangles
        self.sensor_rects = []
        for i in range(10):
            rect = Rectangle((i, 0), 0.8, 0.8, facecolor='white', edgecolor='black')
            self.ax1.add_patch(rect)
            self.sensor_rects.append(rect)
            
        # Robot body
        self.robot_body = Circle((0, 0), 1.5, facecolor='lightblue', alpha=0.7)
        self.ax2.add_patch(self.robot_body)
        
        # Robot direction indicator
        self.robot_direction = self.ax2.arrow(0, 0, 0, 1, head_width=0.5, head_length=0.5, fc='red', ec='red')
        
        # Sensor indicators on robot
        self.sensor_dots = []
        for i in range(10):
            angle = np.pi/2 - (i-4.5)*np.pi/18  # Spread sensors in front
            x = 1.2 * np.cos(angle)
            y = 1.2 * np.sin(angle)
            dot = Circle((x, y), 0.2, facecolor='white', edgecolor='black')
            self.ax2.add_patch(dot)
            self.sensor_dots.append(dot)
            
        # Info text
        self.info_text = self.ax1.text(0, -1.5, '', fontsize=10, fontfamily='monospace')
        
    def create_track(self):
        # Create a simple oval track
        t = np.linspace(0, 2*np.pi, 100)
        x = 5 * np.cos(t) + 5
        y = 8 * np.sin(t) + 5
        self.track_points = list(zip(x, y))
        
        # Draw track
        self.ax2.plot(x, y, 'k--', alpha=0.5, linewidth=2)
        
    def update_sensor_display(self):
        # Update sensor colors based on values
        for i, rect in enumerate(self.sensor_rects):
            if self.sensor_colors[i] == 'black':
                rect.set_facecolor('black')
                rect.set_edgecolor('yellow')
            else:
                rect.set_facecolor('white')
                rect.set_edgecolor('black')
                
        # Update sensor dots on robot
        for i, dot in enumerate(self.sensor_dots):
            if self.sensor_colors[i] == 'black':
                dot.set_facecolor('red')
            else:
                dot.set_facecolor('white')
    
    def update_robot_position(self):
        # Move robot based on speeds (simplified)
        speed_avg = (self.left_speed + self.right_speed) / 2
        turn_factor = (self.right_speed - self.left_speed) * 0.01
        
        self.robot_angle += turn_factor
        self.robot_pos[0] += speed_avg * 0.1 * np.cos(self.robot_angle)
        self.robot_pos[1] += speed_avg * 0.1 * np.sin(self.robot_angle)
        
        # Keep robot near track
        if np.random.random() < 0.1:  # Occasionally correct towards track center
            track_center = np.array([5, 5])
            robot_pos_array = np.array(self.robot_pos)
            direction_to_center = track_center - robot_pos_array
            if np.linalg.norm(direction_to_center) > 8:
                self.robot_angle = np.arctan2(direction_to_center[1], direction_to_center[0])
        
        # Update robot visualization
        self.robot_body.center = self.robot_pos
        self.robot_direction.remove()
        self.robot_direction = self.ax2.arrow(
            self.robot_pos[0], self.robot_pos[1], 
            np.cos(self.robot_angle), np.sin(self.robot_angle),
            head_width=0.5, head_length=0.5, fc='red', ec='red'
        )
        
        # Update sensor positions on robot
        for i, dot in enumerate(self.sensor_dots):
            angle = self.robot_angle + np.pi/2 - (i-4.5)*np.pi/18
            x = self.robot_pos[0] + 1.2 * np.cos(angle)
            y = self.robot_pos[1] + 1.2 * np.sin(angle)
            dot.center = (x, y)
    
    def simulate_sensor_readings(self):
        # Simulate line detection based on robot position relative to track
        robot_pos_array = np.array(self.robot_pos)
        
        # Find closest point on track
        min_dist = float('inf')
        closest_point = None
        for point in self.track_points:
            dist = np.linalg.norm(robot_pos_array - np.array(point))
            if dist < min_dist:
                min_dist = dist
                closest_point = point
        
        if closest_point:
            # Calculate angle to track
            track_vector = np.array([np.cos(self.robot_angle + np.pi/2), 
                                   np.sin(self.robot_angle + np.pi/2)])
            to_track = np.array(closest_point) - robot_pos_array
            cross_product = np.cross(track_vector, to_track/np.linalg.norm(to_track))
            
            # Simulate sensor readings based on position relative to track
            line_offset = cross_product * 5  # Scale factor
            
            # Generate sensor values (0-1000 scale similar to Arduino)
            base_values = [500] * 10
            for i in range(10):
                sensor_pos = (i - 4.5) * 0.5  # Position from -2.25 to 2.25
                if abs(sensor_pos - line_offset) < 0.8:
                    base_values[i] = 800 + random.randint(-50, 50)  # Black line
                else:
                    base_values[i] = 200 + random.randint(-50, 50)  # White surface
            
            self.sensor_values = base_values
            
            # Determine sensor colors based on thresholds
            for i in range(10):
                threshold = 500  # Middle threshold
                if self.sensor_values[i] > threshold:
                    self.sensor_colors[i] = 'black'
                else:
                    self.sensor_colors[i] = 'white'
            
            # Calculate line position error (simplified PID input)
            black_count = sum(1 for color in self.sensor_colors if color == 'black')
            if black_count > 0:
                positions = [i-4.5 for i, color in enumerate(self.sensor_colors) if color == 'black']
                self.line_position = sum(positions) / len(positions)
            else:
                self.line_position = 0
            
            self.error = self.line_position * 10
            self.correction = self.error * 2.0  # Simulate Kp=2
    
    def update_info_text(self):
        info = f"Left Speed: {self.left_speed:.1f}\n"
        info += f"Right Speed: {self.right_speed:.1f}\n"
        info += f"Error: {self.error:.1f}\n"
        info += f"Correction: {self.correction:.1f}\n"
        info += f"Line Pos: {self.line_position:.1f}\n"
        info += f"Sensors: {''.join('B' if c == 'black' else '_' for c in self.sensor_colors)}"
        self.info_text.set_text(info)
    
    def simulate_motor_control(self):
        # Simulate PID motor control
        base_speed = 110
        max_speed = 220
        
        self.left_speed = base_speed - self.correction
        self.right_speed = base_speed + self.correction
        
        # Constrain speeds
        self.left_speed = max(min(self.left_speed, max_speed), -max_speed)
        self.right_speed = max(min(self.right_speed, max_speed), -max_speed)
        
        # Apply minimum speed
        min_speed = 60
        if abs(self.left_speed) > 0 and abs(self.left_speed) < min_speed:
            self.left_speed = min_speed * (1 if self.left_speed > 0 else -1)
        if abs(self.right_speed) > 0 and abs(self.right_speed) < min_speed:
            self.right_speed = min_speed * (1 if self.right_speed > 0 else -1)
    
    def update(self, frame):
        # Main update loop
        self.simulate_sensor_readings()
        self.simulate_motor_control()
        self.update_sensor_display()
        self.update_robot_position()
        self.update_info_text()
        
        # Add current position to trail (every 10 frames)
        if frame % 10 == 0:
            self.robot_trail.append(self.robot_pos.copy())
            
        # Draw trail
        if len(self.robot_trail) > 1:
            trail_x, trail_y = zip(*self.robot_trail)
            self.ax2.plot(trail_x, trail_y, 'b-', alpha=0.5, linewidth=1)
        
        return [self.robot_body, self.robot_direction] + self.sensor_rects + self.sensor_dots + [self.info_text]

# Create and run visualization
def main():
    visualizer = LineFollowerVisualizer()
    ani = animation.FuncAnimation(visualizer.fig, visualizer.update, 
                                interval=100, blit=False, cache_frame_data=False)
    
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    main()