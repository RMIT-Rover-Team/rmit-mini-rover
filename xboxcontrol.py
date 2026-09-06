import os
import socket
import sys
import pygame

# --- CONFIGURATION ---
PI_IP = "10.37.229.48"  # Replace with your Pi's IP
PI_PORT = 5005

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
            # 1. Capture Joystick Analog Inputs
            axis_0 = controller.get_axis(0) # Left/Right
            axis_1 = controller.get_axis(1) # Up/Down
            
            # Apply Deadzone Filtering on the transmitter side
            if abs(axis_0) < 0.15: axis_0 = 0.0
            if abs(axis_1) < 0.15: axis_1 = 0.0

            # 2. Capture Button Inputs
            btn_a = controller.get_button(0) # Handbrake
            btn_b = controller.get_button(1) # Strafe Right
            btn_x = controller.get_button(2) # Strafe Left

            # 3. Compile standard continuous packet
            # Format -> DATA:axis0:axis1:btnA:btnB:btnX
            message = f"DATA:{axis_0:.2f}:{axis_1:.2f}:{btn_a}:{btn_b}:{btn_x}"
            sock.sendto(message.encode(), (PI_IP, PI_PORT))

        clock.tick(60) # High-frequency 60Hz loop

except KeyboardInterrupt:
    print("\n👋 Closing sender.")
    pygame.quit()

