import pycozmo
import pygame
import time
import math
import random

# --- CONFIGURATION ---
WINDOW_SIZE = 800       # 800x800 pixel window
CENTER_X = WINDOW_SIZE // 2
CENTER_Y = WINDOW_SIZE // 2

# Global State
robot_pose = {'x': 0, 'y': 0, 'angle': 0, 'is_bumped': False, 'is_cliff': False}

behavior_states = {"Collision", "Avoid", "Cliff", "Wander"}


def world_to_screen(x, y):
    """ Converts robot mm coordinates to pygame screen coordinates"""
    # TODO: Convert x, y robot pose to location on screen
    # Return screen_x, screen_y

    # TODO update return
    return 0, 0

def on_robot_state(cli, pkt: pycozmo.protocol_encoder.RobotState):
    """ Updates the robot's internal position 30 times a second """
    global robot_pose
    robot_pose['x'] = pkt.pose_x
    robot_pose['y'] = pkt.pose_y
    robot_pose['angle'] = pkt.pose_angle_rad
    
    # Check cliff sensor
    if pkt.cliff_data_raw > 0: 
        robot_pose['is_cliff'] = True
    else:
        robot_pose['is_cliff'] = False

def on_bump(cli, pkt):
    """ Triggered when accelerometer spikes """
    global robot_pose
    robot_pose['is_bumped'] = True
    print("Bumped!")

def run_lab(cli):    
    pygame.init()
    screen = pygame.display.set_mode((WINDOW_SIZE, WINDOW_SIZE))
    pygame.display.set_caption("Cozmo Mapper")
    screen.fill((255, 255, 255)) # Start with White (Unknown) background
    
    # setup listeners for state 
    cli.add_handler(pycozmo.protocol_encoder.RobotState, on_robot_state)
    cli.add_handler(pycozmo.protocol_encoder.RobotPoked, on_bump)
    
    # main loop
    running = True
    state = "Wander"
    
    while running:
        print(f"Current State: {state}")

        # Stop on window exit
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
                cli.stop_all_motors()

        # Get position for screen
        sx, sy = world_to_screen(robot_pose['x'], robot_pose['y'])
        
        if state == "Collision":
            # Stop motors
            cli.stop_all_motors()
            print("Collision! Marking Obstacle.")
            
            # Draw BLACK rectangle at current location
            rect = pygame.Rect(sx-10, sy-10, 20, 20)
            pygame.draw.rect(screen, (0, 0, 0), rect)

            # TODO: Handle the Collision State
            # 1. Reset the 'is_bumped' flag?
            # 2. Determine the next state (Transition)
            
            pass 


        elif state == "Cliff":
            print("Cliff! Marking Obstacle.")
            # Stop motors
            cli.stop_all_motors()
            
            # Draw Red rectangle at current location
            rect = pygame.Rect(sx-10, sy-10, 20, 20)
            pygame.draw.rect(screen, (255, 0, 0), rect)

            # TODO: Handle the Cliff State
            # 1. Reset the 'is_cliff' flag?
            # 2. Determine the next state (Transition)
            
            pass

        elif state == "Avoid":
            # TODO: Handle Avoidance Behavior
            # 1. Send motor commands to back up or turn away for hazard
            # 2. Decide when to return to "Wander" state
            
            pass
            
        elif state == "Wander":
            # Draw green trail at current location (space is free of obstacles)
            pygame.draw.circle(screen, (0, 255, 0), (sx, sy), 5) 
            
            # TODO: Handle Wander Behavior
            # 1. Check for Interrupts (cliff or bump) and change state if needed
            # 2. Send drive commands (short duration, e.g., 0.1s)
            
            pass
                
        else:
            print(f"Unknown State: {state}")

        # Update pygame screen
        pygame.display.flip()

        # Cap framerate/update rate
        time.sleep(0.1)

    pygame.quit()

# Connect to robot
with pycozmo.connect() as cli:
    cli.set_head_angle(0.0)
    cli.set_lift_height(0.0)
    # Enable camera/sensors to ensure data stream works
    cli.enable_camera(True)
    run_lab(cli)