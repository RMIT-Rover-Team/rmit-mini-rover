#include <wiringPi.h>
#include <softPwm.h>
#include <vector>
#include <iostream>
#include <string>
#include <cstring>
#include <algorithm>
#include <cmath>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>

#define PORT 5005
#define BUFFER_SIZE 1024

// Categorised Pin Layouts based on your wiring
const std::vector<int> left_forward_pins   = {23, 24};
const std::vector<int> left_backward_pins  = {26, 27};
const std::vector<int> right_forward_pins  = {1, 16};
const std::vector<int> right_backward_pins = {0, 15};

const std::vector<int> enable_pins = {2, 29, 28, 7, 9};

// Create PWM configuration for all motor pins
void configurePwm(const std::vector<int>& pins) {
    for (int pin : pins) {
        softPwmCreate(pin, 0, 100);
    }
}

// Set a specific side's motor speed (-100 to 100)
void setSideMotors(const std::vector<int>& forward_pins, const std::vector<int>& backward_pins, int speed) {
    if (speed > 0) {
        // Drive Forward: Turn off backward pins, write intensity to forward pins
        for (int pin : backward_pins) softPwmWrite(pin, 0);
        for (int pin : forward_pins) softPwmWrite(pin, speed);
    } else if (speed < 0) {
        // Drive Backward: Turn off forward pins, write intensity to backward pins
        for (int pin : forward_pins) softPwmWrite(pin, 0);
        for (int pin : backward_pins) softPwmWrite(pin, std::abs(speed));
    } else {
        // Stop completely
        for (int pin : forward_pins) softPwmWrite(pin, 0);
        for (int pin : backward_pins) softPwmWrite(pin, 0);
    }
}

// Emergency stop for all side configurations
void stopAllDriveMotors() {
    setSideMotors(left_forward_pins, left_backward_pins, 0);
    setSideMotors(right_forward_pins, right_backward_pins, 0);
}

// Enable all driver enable pins
void startEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, HIGH);
    }
}

// Disable all driver enable pins
void stopEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

int main(void) {
    // --- 1. HARDWARE INITIALISATION ---
    if (wiringPiSetup() == -1) {
        std::cerr << "❌ wiringPi setup failed!" << std::endl;
        return 1;
    }

    configurePwm(left_forward_pins);
    configurePwm(left_backward_pins);
    configurePwm(right_forward_pins);
    configurePwm(right_backward_pins);
    startEnablePins(enable_pins);

    // --- 2. NETWORK SETUP ---
    int server_fd;
    char buffer[BUFFER_SIZE];
    struct sockaddr_in address, client_address;
    socklen_t addr_len = sizeof(client_address);

    if ((server_fd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        std::cerr << "❌ Socket creation failed" << std::endl;
        return 1;
    }

    std::memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(PORT);

    if (bind(server_fd, (const struct sockaddr *)&address, sizeof(address)) < 0) {
        std::cerr << "❌ Socket bind failed" << std::endl;
        return 1;
    }

    std::cout << "📡 Live 360° Robot Steering Online. Listening on UDP port " << PORT << "..." << std::endl;

    // Track the continuous state of the controller sticks (-100 to 100 scale)
    int current_forward_value = 0; // Throttle
    int current_turn_value = 0;    // Steering

    // --- 3. LIVE RX PROCESSING LOOP ---
    try {
        while (true) {
            int len = recvfrom(server_fd, (char *)buffer, BUFFER_SIZE - 1, 0,
                               (struct sockaddr *)&client_address, &addr_len);

            if (len > 0) {
                buffer[len] = '\0';
                std::string msg(buffer);

                size_t first_colon = msg.find(':');
                if (first_colon != std::string::npos) {
                    std::string type = msg.substr(0, first_colon);

                    if (type == "AXIS") {
                        size_t second_colon = msg.find(':', first_colon + 1);
                        int axis_num = std::stoi(msg.substr(first_colon + 1, second_colon - first_colon - 1));
                        float axis_val = std::stof(msg.substr(second_colon + 1));

                        // Filter out minor stick drift with a deadzone check
                        if (std::abs(axis_val) < 0.15f) axis_val = 0.0f;

                        // Axis 1 = Left Stick Up/Down (Invert it so Pushing UP = Positive Throttle)
                        if (axis_num == 1) {
                            current_forward_value = static_cast<int>(-axis_val * 100);
                        }
                        // Axis 0 = Left Stick Left/Right
                        else if (axis_num == 0) {
                            current_turn_value = static_cast<int>(axis_val * 100);
                        }

                        // --- ARCADE MIXING LOGIC ---
                        int left_speed  = current_forward_value + current_turn_value;
                        int right_speed = current_forward_value - current_turn_value;

                        // Ensure values stay strictly inside standard PWM boundaries (-100 to 100)
                        left_speed  = std::max(-100, std::min(100, left_speed));
                        right_speed = std::max(-100, std::min(100, right_speed));

                        // Commit speeds directly to separate sides
                        setSideMotors(left_forward_pins, left_backward_pins, left_speed);
                        setSideMotors(right_forward_pins, right_backward_pins, right_speed);
                    }
                    else if (type == "BTN") {
                        size_t second_colon = msg.find(':', first_colon + 1);
                        int btn_num = std::stoi(msg.substr(first_colon + 1, second_colon - first_colon - 1));
                        int btn_state = std::stoi(msg.substr(second_colon + 1));

                        // Print every button press/release to the console
                        std::cout << "🔘 Received Button " << btn_num
                                  << (btn_state == 1 ? " PRESSED" : " RELEASED") << std::endl;

                        // Button A active handbrake safety override
                        if (btn_num == 0 && btn_state == 1) {
                            std::cout << "🛑 Handbrake Triggered!" << std::endl;
                            current_forward_value = 0;
                            current_turn_value = 0;
                            stopAllDriveMotors();
                        }
                    }
                }
            }
        }
    }
    catch (...) {
        std::cout << "\nTerminating application execution safely." << std::endl;
    }

    // --- 4. SAFE HARDWARE SHUTDOWN ---
    stopAllDriveMotors();
    stopEnablePins(enable_pins);
    close(server_fd);
    return 0;
}
