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

// Individual Pin Layouts for independent wheel control
const int LF_FWD = 23; const int LF_BWD = 26; // Left Front
const int LR_FWD = 24; const int LR_BWD = 27; // Left Rear
const int RF_FWD = 1;  const int RF_BWD = 0;  // Right Front
const int RR_FWD = 16; const int RR_BWD = 15; // Right Rear

const std::vector<int> all_motor_pins = {23, 26, 24, 27, 1, 0, 16, 15};
const std::vector<int> enable_pins = {2, 29, 28, 7, 9};

void configurePwm() {
    for (int pin : all_motor_pins) {
        softPwmCreate(pin, 0, 100);
    }
}

// Stop all physical drive pins
void stopAllDriveMotors() {
    for (int pin : all_motor_pins) {
        softPwmWrite(pin, 0);
    }
}

// Helper to write to an explicit direction pair
void driveMotorPair(int fwd_pin, int bwd_pin, int speed) {
    if (speed > 0) {
        softPwmWrite(bwd_pin, 0);
        softPwmWrite(fwd_pin, speed);
    } else if (speed < 0) {
        softPwmWrite(fwd_pin, 0);
        softPwmWrite(bwd_pin, std::abs(speed));
    } else {
        softPwmWrite(fwd_pin, 0);
        softPwmWrite(bwd_pin, 0);
    }
}

void startEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, HIGH);
    }
}

void stopEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

int main(void) {
    if (wiringPiSetup() == -1) {
        std::cerr << "❌ wiringPi setup failed!" << std::endl;
        return 1;
    }

    configurePwm();
    startEnablePins(enable_pins);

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

    std::cout << "📡 Strafing Rover Receiver Online. Listening on UDP port " << PORT << "..." << std::endl;

    int current_forward_value = 0;
    int current_turn_value = 0;
    bool is_strafing = false;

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

                    if (type == "AXIS" && !is_strafing) {
                        size_t second_colon = msg.find(':', first_colon + 1);
                        int axis_num = std::stoi(msg.substr(first_colon + 1, second_colon - first_colon - 1));
                        float axis_val = std::stof(msg.substr(second_colon + 1));

                        if (std::abs(axis_val) < 0.15f) axis_val = 0.0f;

                        if (axis_num == 1) current_forward_value = static_cast<int>(-axis_val * 100);
                        else if (axis_num == 0) current_turn_value = static_cast<int>(axis_val * 100);

                        // Explicit neutral stop: if both axes are dead-zoned to 0,
                        // force every motor pin off directly rather than trusting
                        // the mixer math to land exactly on 0/0.
                        if (current_forward_value == 0 && current_turn_value == 0) {
                            stopAllDriveMotors();
                        } else {
                            // Mix Arcade standard steering
                            int left_speed  = current_forward_value + current_turn_value;
                            int right_speed = current_forward_value - current_turn_value;

                            left_speed  = std::max(-100, std::min(100, left_speed));
                            right_speed = std::max(-100, std::min(100, right_speed));

                            // Write to all 4 corners
                            driveMotorPair(LF_FWD, LF_BWD, left_speed);
                            driveMotorPair(LR_FWD, LR_BWD, left_speed);
                            driveMotorPair(RF_FWD, RF_BWD, right_speed);
                            driveMotorPair(RR_FWD, RR_BWD, right_speed);
                        }
                    }
                    else if (type == "BTN") {
                        size_t second_colon = msg.find(':', first_colon + 1);
                        int btn_num = std::stoi(msg.substr(first_colon + 1, second_colon - first_colon - 1));
                        int btn_state = std::stoi(msg.substr(second_colon + 1));

                        // Button A (0): Emergency Handbrake
                        if (btn_num == 0 && btn_state == 1) {
                            current_forward_value = 0; current_turn_value = 0;
                            is_strafing = false;
                            stopAllDriveMotors();
                        }
                        // Button B (1): "Strafe Right" -> now the standard LEFT turn
                        // (mirror of the uploaded diagram: left side backward, right side forward)
                        else if (btn_num == 1) {
                            if (btn_state == 1) {
                                is_strafing = true;
                                driveMotorPair(LF_FWD, LF_BWD, -100); // LF Backward
                                driveMotorPair(LR_FWD, LR_BWD, -100); // LR Backward
                                driveMotorPair(RF_FWD, RF_BWD, 100);  // RF Forward
                                driveMotorPair(RR_FWD, RR_BWD, 100);  // RR Forward
                            } else {
                                is_strafing = false;
                                stopAllDriveMotors();
                            }
                        }
                        // Button X (2): "Strafe Left" -> now the standard RIGHT turn
                        // (matches uploaded diagram: left side forward, right side backward)
                        else if (btn_num == 2) {
                            if (btn_state == 1) {
                                is_strafing = true;
                                driveMotorPair(LF_FWD, LF_BWD, 100);  // LF Forward
                                driveMotorPair(LR_FWD, LR_BWD, 100);  // LR Forward
                                driveMotorPair(RF_FWD, RF_BWD, -100); // RF Backward
                                driveMotorPair(RR_FWD, RR_BWD, -100); // RR Backward
                            } else {
                                is_strafing = false;
                                stopAllDriveMotors();
                            }
                        }
                    }
                }
            }
        }
    }
    catch (...) {}

    stopAllDriveMotors();
    stopEnablePins(enable_pins);
    close(server_fd);
    return 0;
}
