import os
import socket
import sys
import pygame

from dotenv import load_dotenv

load_dotenv() # Read the .env file

# --- CONFIGURATION ---
PI_IP = os.getenv("IP") 
PI_PORT = int(os.getenv("PORT"))

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"

pygame.init()
pygame.joystick.init()

screen = pygame.display.set_mode((300, 200))
pygame.display.set_caption("Continuous Robot Broadcast")

print(f"🚀 Streaming real-time telemetry to {PI_IP}:{PI_PORT}...")

clock = pygame.time.Clock()
controller = None

try:
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                sys.exit()
            if event.type == pygame.JOYDEVICEADDED:
                controller = pygame.joystick.Joystick(event.device_index)
                controller.init()
                print(f"🎮 Connected to: {controller.get_name()}")

        if controller:
            # Controller left joystick
            left_lr = controller.get_axis(0) # Left/Right
            left_ud = controller.get_axis(1) # Up/Down

            # Controller right joystick
            right_lr = controller.get_axis(2) # 
            right_ud = controller.get_axis(3) # 
            
            # Deadzone handling to prevent stickdrift
            if abs(left_lr) < 0.15: left_lr = 0.0 
            if abs(left_ud) < 0.15: left_ud = 0.0
            if abs(right_lr) < 0.15: right_lr = 0.0
            if abs(right_ud) < 0.15: right_ud = 0.0

            # Right-side button inputs
            btn_a = controller.get_button(0) # Input A
            btn_b = controller.get_button(1) # Input B
            btn_x = controller.get_button(2) # Input X
            btn_y = controller.get_button(3) # Input Y

            # Front of controller (Bumpers and Triggers)
            bumper_l = controller.get_button(4) # Left Bumper
            bumper_r = controller.get_button(5) # Right Bumper
            trigger_l = controller.get_axis(4) # Left Trigger
            trigger_r = controller.get_axis(5) # Right Trigger

            # 3. Compile standard continuous packet
            # Format -> DATA:axis0:axis1:btnA:btnB:btnX:btnLB:btnRB:triggerLT:triggerRT
            message = f"DATA:{left_lr:.2f}:{left_ud:.2f}:{right_lr:.2f}:{right_ud:.2f}:{btn_a}:{btn_b}:{btn_x}:{btn_y}:{bumper_l}:{bumper_r}:{trigger_l:.2f}:{trigger_r:.2f}"
            print(message)
            sock.sendto(message.encode(), (PI_IP, PI_PORT))

        clock.tick(60) # High-frequency 60Hz loop

except KeyboardInterrupt:
    print("\n👋 Closing sender.")
    pygame.quit()

