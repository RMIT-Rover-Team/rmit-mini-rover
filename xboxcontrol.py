import os
import socket
import sys
import pygame

# --- CONFIGURATION ---
# Change this to your Raspberry Pi's actual local Wi-Fi IP address
PI_IP = "10.37.229.48"
PI_PORT = 5005

# Setup UDP Socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# Force macOS to allow background hardware tracking
os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"

pygame.init()
pygame.joystick.init()

# Setup standard window context required by macOS
screen = pygame.display.set_mode((300, 200))
pygame.display.set_caption("Press Controller Buttons")

# Keep track of active controllers
joysticks = {}

print(f"🚀 Streaming Xbox inputs to Raspberry Pi at {PI_IP}:{PI_PORT}...")
print("⚠️ CRITICAL: Click on the 'Press Controller Buttons' window to focus it! ⚠️\n")

clock = pygame.time.Clock()

try:
    while True:
        # Check the operating system event queue
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                sys.exit()

            # Handle controller connection dynamically
            if event.type == pygame.JOYDEVICEADDED:
                joy = pygame.joystick.Joystick(event.device_index)
                joy.init()
                joysticks[joy.get_instance_id()] = joy
                print(f"🎮 Controller Connected: {joy.get_name()}")

                # Notify Pi a controller connected
                msg = f"CONNECT:{joy.get_name()}"
                sock.sendto(msg.encode(), (PI_IP, PI_PORT))

            # Handle controller disconnection
            elif event.type == pygame.JOYDEVICEREMOVED:
                if event.instance_id in joysticks:
                    name = joysticks[event.instance_id].get_name()
                    print(f"❌ Controller Disconnected: {name}")
                    del joysticks[event.instance_id]

                    # Notify Pi a controller disconnected
                    msg = f"DISCONNECT:{name}"
                    sock.sendto(msg.encode(), (PI_IP, PI_PORT))

            # 1. Listen for Button Inputs
            elif event.type == pygame.JOYBUTTONDOWN:
                print(f"🔘 Button {event.button} pressed!")
                msg = f"BTN:{event.button}:1"
                sock.sendto(msg.encode(), (PI_IP, PI_PORT))

            elif event.type == pygame.JOYBUTTONUP:
                print(f"⚪ Button {event.button} released!")
                msg = f"BTN:{event.button}:0"
                sock.sendto(msg.encode(), (PI_IP, PI_PORT))

            # 2. Listen for Analog Stick / Trigger Movements
            elif event.type == pygame.JOYAXISMOTION:
                if abs(event.value) > 0.15:  # Deadzone to filter out stick drift
                    print(f"🕹️ Axis {event.axis} shifted to {event.value:.2f}")
                    msg = f"AXIS:{event.axis}:{event.value:.2f}"
                    sock.sendto(msg.encode(), (PI_IP, PI_PORT))

            # 3. Listen for D-Pad Movements
            elif event.type == pygame.JOYHATMOTION:
                print(f"🧭 D-Pad changed position to {event.value}")
                msg = f"HAT:{event.value[0]}:{event.value[1]}"
                sock.sendto(msg.encode(), (PI_IP, PI_PORT))

        clock.tick(60)

except KeyboardInterrupt:
    print("\n👋 Closing program.")
    pygame.quit()
