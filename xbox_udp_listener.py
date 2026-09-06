import socket

# --- CONFIGURATION ---
UDP_IP = "0.0.0.0"  # Listens on all local Wi-Fi interfaces
UDP_PORT = 5005

# Setup UDP Server Socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

print(f"📡 Pi Confirmation Server active on port {UDP_PORT}...")
print("Waiting for Mac controller input packets...\n")

try:
    while True:
        # Buffer size is 1024 bytes
        data, addr = sock.recvfrom(1024)
        message = data.decode()

        # Log exactly what was caught
        print(f"✅ Received packet from {addr[0]} -> Raw Signal: Data='{message}'")

except KeyboardInterrupt:
    print("\n👋 Shutting down network server.")
    sock.close()
