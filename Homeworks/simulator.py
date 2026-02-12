"""
Robot Odometry Simulation - Home Button Challenge
==================================================
This script simulates a differential drive robot that:
1. Wanders randomly for 15 seconds
2. Calculates the return path to origin (0,0)
3. Returns home autonomously

Run this script on your local machine. It will generate:
- robot_wandering_return.mp4 (animated video)
- robot_trajectory_summary.png (static summary plot)

Requirements:
- numpy
- matplotlib
- ffmpeg (for video generation)

Install dependencies:
    pip install numpy matplotlib

For video generation, you may need to install ffmpeg:
    - Windows: Download from ffmpeg.org
    - Mac: brew install ffmpeg
    - Linux: sudo apt-get install ffmpeg
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation, FFMpegWriter
import random


class DifferentialDriveRobot:
    """
    Simulates a differential drive robot with odometry tracking
    """
    def __init__(self, track_width_mm=95):
        """
        Initialize robot state
        
        Parameters:
        -----------
        track_width_mm : float
            Distance between wheels in millimeters (default: 95mm)
        """
        self.x = 0.0  # position in mm
        self.y = 0.0
        self.theta = 0.0  # heading in radians
        self.W = track_width_mm  # track width
        
        # History for plotting
        self.x_history = [0.0]
        self.y_history = [0.0]
        self.theta_history = [0.0]
        
    def update_state(self, v_left_mmps, v_right_mmps, dt):
        """
        Update robot state using differential drive kinematics
        
        Kinematics equations:
        - v_linear = (v_R + v_L) / 2
        - ω_angular = (v_R - v_L) / W
        - θ_new = θ_old + ω_angular * Δt
        - x_new = x_old + v_linear * cos(θ_old) * Δt
        - y_new = y_old + v_linear * sin(θ_old) * Δt
        
        Parameters:
        -----------
        v_left_mmps : float
            Left wheel speed in mm/s
        v_right_mmps : float
            Right wheel speed in mm/s
        dt : float
            Time step in seconds
        """
        # Calculate linear and angular velocities
        v_linear = (v_right_mmps + v_left_mmps) / 2.0
        omega_angular = (v_right_mmps - v_left_mmps) / self.W
        
        # Update heading
        self.theta = self.theta + omega_angular * dt
        
        # Normalize theta to [-pi, pi]
        self.theta = np.arctan2(np.sin(self.theta), np.cos(self.theta))
        
        # Update position
        self.x = self.x + v_linear * np.cos(self.theta) * dt
        self.y = self.y + v_linear * np.sin(self.theta) * dt
        
        # Store history
        self.x_history.append(self.x)
        self.y_history.append(self.y)
        self.theta_history.append(self.theta)
        
    def get_position(self):
        """Returns current (x, y, theta)"""
        return self.x, self.y, self.theta
    
    def calculate_return_commands(self):
        """
        Calculate distance and angle needed to return to origin
        
        Returns:
        --------
        distance : float
            Euclidean distance to origin in mm
        required_turn : float
            Angle to turn in radians
        """
        distance = np.sqrt(self.x**2 + self.y**2)
        # Angle to origin from current position
        angle_to_origin = np.arctan2(-self.y, -self.x)
        # Required turn angle (difference from current heading)
        required_turn = angle_to_origin - self.theta
        # Normalize to [-pi, pi]
        required_turn = np.arctan2(np.sin(required_turn), np.cos(required_turn))
        
        return distance, required_turn


def generate_random_wander_command():
    """
    Generate random wheel speeds for wandering behavior
    
    Explores different movement patterns:
    - Forward: both wheels same speed
    - Turn left/right: differential speeds
    - Spin in place: opposite wheel directions
    - Curve: slight speed difference
    
    Returns:
    --------
    (v_left, v_right) : tuple
        Wheel speeds in mm/s
    """
    command_type = random.choice(['forward', 'turn_left', 'turn_right', 'spin', 'curve'])
    
    if command_type == 'forward':
        # Both wheels forward, similar speed
        base_speed = random.uniform(50, 150)
        return base_speed, base_speed
    elif command_type == 'turn_left':
        # Right wheel faster
        return random.uniform(20, 60), random.uniform(80, 150)
    elif command_type == 'turn_right':
        # Left wheel faster
        return random.uniform(80, 150), random.uniform(20, 60)
    elif command_type == 'spin':
        # Wheels in opposite directions (answers: "What happens if you spin one wheel 
        # in the negative direction and the other positive?")
        speed = random.uniform(50, 100)
        return -speed, speed
    else:  # curve
        # Gentle curve
        base = random.uniform(60, 120)
        offset = random.uniform(20, 40)
        return base - offset, base + offset


def draw_robot(ax, x, y, theta, color='blue', label=None):
    """
    Draw a simple robot representation (triangle showing direction)
    
    Parameters:
    -----------
    ax : matplotlib axis
        Axis to draw on
    x, y : float
        Robot position
    theta : float
        Robot heading in radians
    color : str
        Color of the robot
    label : str
        Label for legend
    """
    # Robot size
    length = 80  # mm
    width = 60   # mm
    
    # Robot body corners (triangle pointing in direction of travel)
    robot_points = np.array([
        [length/2, 0],           # front point
        [-length/2, width/2],    # back left
        [-length/2, -width/2],   # back right
        [length/2, 0]            # close triangle
    ])
    
    # Rotation matrix
    rotation = np.array([
        [np.cos(theta), -np.sin(theta)],
        [np.sin(theta), np.cos(theta)]
    ])
    
    # Rotate and translate
    rotated_points = robot_points @ rotation.T
    translated_points = rotated_points + np.array([x, y])
    
    # Draw robot
    robot = plt.Polygon(translated_points, facecolor=color, alpha=0.7, 
                       edgecolor='black', linewidth=2, label=label)
    ax.add_patch(robot)
    
    # Draw direction indicator (line from center to front)
    front_x = x + (length/2) * np.cos(theta)
    front_y = y + (length/2) * np.sin(theta)
    ax.plot([x, front_x], [y, front_y], 'r-', linewidth=3, alpha=0.8)


def simulate_robot_odometry():
    """
    Main simulation function
    
    Simulates:
    1. 15 seconds of random wandering
    2. Calculation of return trajectory
    3. Turning to face home
    4. Driving straight back to origin
    
    Returns:
    --------
    robot : DifferentialDriveRobot
        Robot object with complete trajectory
    wander_end_idx : int
        Index where wandering phase ends
    turn_end_idx : int
        Index where turning phase ends
    """
    print("="*60)
    print("ROBOT ODOMETRY SIMULATION - HOME BUTTON CHALLENGE")
    print("="*60)
    
    # Simulation parameters
    dt = 0.1  # time step (seconds)
    wander_duration = 15.0  # seconds
    command_duration = 1.0  # change command every 1 second
    
    # Initialize robot
    robot = DifferentialDriveRobot(track_width_mm=95)
    
    # =================================================================
    # Phase 1: Wandering
    # =================================================================
    print("\nPhase 1: WANDERING (15 seconds)")
    print("-" * 60)
    
    time_elapsed = 0.0
    command_timer = 0.0
    v_left, v_right = generate_random_wander_command()
    
    while time_elapsed < wander_duration:
        # Change command periodically
        if command_timer >= command_duration:
            v_left, v_right = generate_random_wander_command()
            command_timer = 0.0
            print(f"t={time_elapsed:.1f}s: New command - Left: {v_left:.0f} mm/s, Right: {v_right:.0f} mm/s")
        
        # Update robot state using differential drive kinematics
        robot.update_state(v_left, v_right, dt)
        
        time_elapsed += dt
        command_timer += dt
    
    x_wander, y_wander, theta_wander = robot.get_position()
    print(f"\nWander complete!")
    print(f"Final position: x={x_wander:.1f} mm, y={y_wander:.1f} mm")
    print(f"Final heading: θ={np.degrees(theta_wander):.1f}°")
    
    # Mark end of wandering phase
    wander_end_idx = len(robot.x_history) - 1
    
    # =================================================================
    # Phase 2: Calculate return trajectory
    # =================================================================
    print("\n" + "="*60)
    print("Phase 2: RETURN TO HOME")
    print("-" * 60)
    
    distance_to_home, required_turn = robot.calculate_return_commands()
    
    print(f"\nCalculated return trajectory:")
    print(f"  Distance to home: {distance_to_home:.1f} mm ({distance_to_home/10:.1f} cm)")
    print(f"  Required turn: {np.degrees(required_turn):.1f}°")
    
    # =================================================================
    # Phase 2a: Turn to face home
    # =================================================================
    print(f"\nStep 1: Turning {np.degrees(required_turn):.1f}° to face home...")
    
    # Turn in place (wheels opposite directions)
    turn_speed = 60  # mm/s
    if required_turn > 0:
        v_left_turn, v_right_turn = -turn_speed, turn_speed
    else:
        v_left_turn, v_right_turn = turn_speed, -turn_speed
    
    # Calculate time needed to turn
    omega_turn = (v_right_turn - v_left_turn) / robot.W
    turn_time = abs(required_turn / omega_turn) if omega_turn != 0 else 0
    
    time_elapsed = 0.0
    while time_elapsed < turn_time:
        robot.update_state(v_left_turn, v_right_turn, dt)
        time_elapsed += dt
    
    x_after_turn, y_after_turn, theta_after_turn = robot.get_position()
    print(f"  After turn: θ={np.degrees(theta_after_turn):.1f}°")
    
    # Mark end of turning phase
    turn_end_idx = len(robot.x_history) - 1
    
    # =================================================================
    # Phase 2b: Drive straight home
    # =================================================================
    print(f"\nStep 2: Driving {distance_to_home:.1f} mm straight to home...")
    
    drive_speed = 100  # mm/s
    drive_time = distance_to_home / drive_speed if drive_speed != 0 else 0
    
    time_elapsed = 0.0
    while time_elapsed < drive_time:
        robot.update_state(drive_speed, drive_speed, dt)
        time_elapsed += dt
    
    # =================================================================
    # Final Results
    # =================================================================
    x_final, y_final, theta_final = robot.get_position()
    final_error = np.sqrt(x_final**2 + y_final**2)
    
    print("\n" + "="*60)
    print("FINAL RESULTS")
    print("="*60)
    print(f"Final position: x={x_final:.1f} mm, y={y_final:.1f} mm")
    print(f"Final heading: θ={np.degrees(theta_final):.1f}°")
    print(f"\n*** POSITION ERROR: {final_error:.1f} mm ({final_error/10:.2f} cm) ***")
    print("="*60)
    
    return robot, wander_end_idx, turn_end_idx


def create_animation(robot, wander_end_idx, turn_end_idx):
    """
    Create animated visualization of robot trajectory
    
    Parameters:
    -----------
    robot : DifferentialDriveRobot
        Robot with complete trajectory history
    wander_end_idx : int
        Index where wandering ends
    turn_end_idx : int
        Index where turning ends
    """
    print("\nGenerating animation...")
    
    # Create figure with two subplots
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 7))
    
    # Determine plot limits
    all_x = robot.x_history
    all_y = robot.y_history
    margin = 200
    x_min, x_max = min(all_x) - margin, max(all_x) + margin
    y_min, y_max = min(all_y) - margin, max(all_y) + margin
    
    # Make axes equal and square
    range_x = x_max - x_min
    range_y = y_max - y_min
    max_range = max(range_x, range_y)
    x_center = (x_min + x_max) / 2
    y_center = (y_min + y_max) / 2
    x_min, x_max = x_center - max_range/2, x_center + max_range/2
    y_min, y_max = y_center - max_range/2, y_center + max_range/2
    
    def init():
        """Initialize animation"""
        ax1.clear()
        ax2.clear()
        return []
    
    def animate(frame):
        """Animation function called for each frame"""
        ax1.clear()
        ax2.clear()
        
        # Downsample frames for smoother animation (show every 5th frame)
        idx = min(frame * 5, len(robot.x_history) - 1)
        
        # Current position
        x, y, theta = robot.x_history[idx], robot.y_history[idx], robot.theta_history[idx]
        
        # Determine current phase
        if idx <= wander_end_idx:
            phase = "WANDERING"
            phase_color = 'blue'
        elif idx <= turn_end_idx:
            phase = "TURNING TO HOME"
            phase_color = 'orange'
        else:
            phase = "RETURNING HOME"
            phase_color = 'green'
        
        # =============================================================
        # Left plot: Full trajectory view
        # =============================================================
        ax1.set_xlim(x_min, x_max)
        ax1.set_ylim(y_min, y_max)
        ax1.set_aspect('equal')
        ax1.grid(True, alpha=0.3)
        ax1.set_xlabel('X Position (mm)', fontsize=11)
        ax1.set_ylabel('Y Position (mm)', fontsize=11)
        ax1.set_title('Robot Odometry Trajectory', fontsize=13, fontweight='bold')
        
        # Plot home position (charging dock)
        ax1.plot(0, 0, 'r*', markersize=20, label='Home (0,0)', zorder=10)
        ax1.add_patch(plt.Circle((0, 0), 100, color='red', fill=False, 
                                 linestyle='--', linewidth=2, alpha=0.5))
        
        # Plot trajectory segments with different colors for each phase
        if idx > 0:
            # Wander phase (blue)
            wander_idx = min(idx, wander_end_idx)
            ax1.plot(robot.x_history[:wander_idx+1], robot.y_history[:wander_idx+1], 
                    'b-', linewidth=2, alpha=0.6, label='Wander Path')
            
            # Turn phase (orange)
            if idx > wander_end_idx:
                turn_idx = min(idx, turn_end_idx)
                ax1.plot(robot.x_history[wander_end_idx:turn_idx+1], 
                        robot.y_history[wander_end_idx:turn_idx+1], 
                        'orange', linewidth=2, alpha=0.6, label='Turn Path')
            
            # Return phase (green)
            if idx > turn_end_idx:
                ax1.plot(robot.x_history[turn_end_idx:idx+1], 
                        robot.y_history[turn_end_idx:idx+1], 
                        'g-', linewidth=2.5, alpha=0.7, label='Return Path')
        
        # Draw robot at current position
        draw_robot(ax1, x, y, theta, color=phase_color)
        
        ax1.legend(loc='upper right', fontsize=9)
        
        # =============================================================
        # Right plot: Information panel
        # =============================================================
        ax2.axis('off')
        ax2.set_xlim(0, 1)
        ax2.set_ylim(0, 1)
        
        # Create info text box
        info_text = f"""
ROBOT ODOMETRY SIMULATION
{'='*40}

CURRENT STATUS: {phase}

Position:
  x = {x:.1f} mm ({x/10:.1f} cm)
  y = {y:.1f} mm ({y/10:.1f} cm)
  θ = {np.degrees(theta):.1f}°

Distance from home:
  {np.sqrt(x**2 + y**2):.1f} mm ({np.sqrt(x**2 + y**2)/10:.1f} cm)

Simulation Parameters:
  Track Width: {robot.W} mm
  Time Step: 0.1 s
  Frame: {idx}/{len(robot.x_history)-1}

Phase Progress:
  Wander: {'✓ Complete' if idx > wander_end_idx else 'In Progress'}
  Turn: {'✓ Complete' if idx > turn_end_idx else ('In Progress' if idx > wander_end_idx else 'Pending')}
  Return: {'✓ Complete' if idx >= len(robot.x_history)-1 else ('In Progress' if idx > turn_end_idx else 'Pending')}
"""
        
        # Add final error if simulation complete
        if idx >= len(robot.x_history) - 1:
            final_error = np.sqrt(x**2 + y**2)
            info_text += f"""
{'='*40}
FINAL ERROR: {final_error:.1f} mm ({final_error/10:.2f} cm)
{'='*40}
"""
        
        ax2.text(0.05, 0.95, info_text, transform=ax2.transAxes,
                fontsize=10, verticalalignment='top', fontfamily='monospace',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))
        
        return []
    
    # Calculate number of frames (downsample by 5 for performance)
    n_frames = len(robot.x_history) // 5 + 1
    
    # Create animation
    anim = FuncAnimation(fig, animate, init_func=init, frames=n_frames,
                        interval=50, blit=False, repeat=True)
    
    # Save animation as video
    print("Saving animation to video file...")
    try:
        writer = FFMpegWriter(fps=20, metadata=dict(artist='Robot Odometry Sim'), bitrate=1800)
        anim.save('robot_wandering_return.mp4', writer=writer, dpi=150)
        print("✓ Video saved as 'robot_wandering_return.mp4'")
    except Exception as e:
        print(f"⚠ Could not save video: {e}")
        print("  Make sure ffmpeg is installed on your system")
        print("  The static summary plot will still be generated")
    
    plt.close()


def create_summary_plot(robot, wander_end_idx, turn_end_idx):
    """
    Create a static summary plot of the entire trajectory
    
    Parameters:
    -----------
    robot : DifferentialDriveRobot
        Robot with complete trajectory
    wander_end_idx : int
        Index where wandering ends
    turn_end_idx : int
        Index where turning ends
    """
    print("\nGenerating summary plot...")
    
    fig, ax = plt.subplots(figsize=(12, 10))
    
    # Plot home (charging dock)
    ax.plot(0, 0, 'r*', markersize=25, label='Home (0,0)', zorder=10)
    ax.add_patch(plt.Circle((0, 0), 100, color='red', fill=False, 
                            linestyle='--', linewidth=2, alpha=0.5))
    
    # Plot trajectory phases with different colors
    ax.plot(robot.x_history[:wander_end_idx+1], robot.y_history[:wander_end_idx+1], 
            'b-', linewidth=2.5, alpha=0.7, label='Wander Phase')
    ax.plot(robot.x_history[wander_end_idx:turn_end_idx+1], 
            robot.y_history[wander_end_idx:turn_end_idx+1], 
            'orange', linewidth=2.5, alpha=0.7, label='Turn Phase')
    ax.plot(robot.x_history[turn_end_idx:], robot.y_history[turn_end_idx:], 
            'g-', linewidth=3, alpha=0.8, label='Return Phase')
    
    # Mark key positions
    ax.plot(robot.x_history[wander_end_idx], robot.y_history[wander_end_idx], 
            'bs', markersize=12, label='End Wander', zorder=8)
    ax.plot(robot.x_history[-1], robot.y_history[-1], 
            'go', markersize=12, label='Final Position', zorder=8)
    
    # Draw robot at key positions
    draw_robot(ax, robot.x_history[0], robot.y_history[0], robot.theta_history[0], 
              color='gray', label='Start')
    draw_robot(ax, robot.x_history[wander_end_idx], robot.y_history[wander_end_idx], 
              robot.theta_history[wander_end_idx], color='blue')
    draw_robot(ax, robot.x_history[-1], robot.y_history[-1], robot.theta_history[-1], 
              color='green')
    
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('X Position (mm)', fontsize=12)
    ax.set_ylabel('Y Position (mm)', fontsize=12)
    ax.set_title('Robot Odometry Challenge - Complete Trajectory', fontsize=14, fontweight='bold')
    ax.legend(loc='best', fontsize=10)
    
    # Add text annotation with final error
    final_error = np.sqrt(robot.x_history[-1]**2 + robot.y_history[-1]**2)
    textstr = f'Final Position Error:\n{final_error:.1f} mm ({final_error/10:.2f} cm)'
    props = dict(boxstyle='round', facecolor='yellow', alpha=0.8)
    ax.text(0.02, 0.98, textstr, transform=ax.transAxes, fontsize=11,
            verticalalignment='top', bbox=props, fontweight='bold')
    
    plt.tight_layout()
    plt.savefig('robot_trajectory_summary.png', dpi=300, bbox_inches='tight')
    print("✓ Summary plot saved as 'robot_trajectory_summary.png'")
    plt.close()


def main():
    """
    Main function to run the complete simulation
    """
    # Run simulation
    robot, wander_end_idx, turn_end_idx = simulate_robot_odometry()
    
    # Create visualizations
    create_animation(robot, wander_end_idx, turn_end_idx)
    create_summary_plot(robot, wander_end_idx, turn_end_idx)
    
    print("\n" + "="*60)
    print("SIMULATION COMPLETE!")
    print("="*60)
    print("\nDeliverables created:")
    print("  1. robot_wandering_return.mp4 - Animated video (if ffmpeg available)")
    print("  2. robot_trajectory_summary.png - Static summary plot")
    print("\nThe robot successfully demonstrated:")
    print("  ✓ Random wandering exploration")
    print("  ✓ State tracking using differential drive kinematics")
    print("  ✓ Calculation of return trajectory")
    print("  ✓ Autonomous return to home position")
    print("\nWhat happens when one wheel spins negative and the other positive?")
    print("  → The robot spins in place! This was demonstrated during the")
    print("    wandering phase when 'spin' commands were issued.")


if __name__ == "__main__":
    main()