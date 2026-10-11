#include <wiringPi.h>
#include <softPwm.h>
#include <vector>
#include <string>
#include <iostream>
#include <algorithm>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <csignal>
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

// Set to 0 by SIGINT (Ctrl+C) / SIGTERM so the main loop can exit and clean up
volatile sig_atomic_t running = 1;

void handleSignal(int) {
    running = 0;
}

void configurePwm() {
    for (int pin : all_motor_pins) {
        softPwmCreate(pin, 0, 100);
    }
}

void stopAllDriveMotors() {
    for (int pin : all_motor_pins) {
        softPwmWrite(pin, 0);
    }
}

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

    // Install signal handlers. sa_flags = 0 (no SA_RESTART) so a blocked
    // recvfrom() is interrupted and returns, letting the loop see running == 0.
    struct sigaction sa;
    std::memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handleSignal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    configurePwm();
    startEnablePins(enable_pins);

    int server_fd;
    char buffer[BUFFER_SIZE];
    struct sockaddr_in address, client_address;
    socklen_t addr_len = sizeof(client_address);

    if ((server_fd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        std::cerr << "❌ Socket creation failed" << std::endl;
        stopAllDriveMotors();
        stopEnablePins(enable_pins);
        return 1;
    }

    std::memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(PORT);

    if (bind(server_fd, (const struct sockaddr *)&address, sizeof(address)) < 0) {
        std::cerr << "❌ Socket bind failed" << std::endl;
        stopAllDriveMotors();
        stopEnablePins(enable_pins);
        close(server_fd);
        return 1;
    }

    std::cout << "📡 Custom Mecanum Strafe Receiver Active on Port " << PORT << "..." << std::endl;

    try {
        while (running) {
            int len = recvfrom(server_fd, (char *)buffer, BUFFER_SIZE - 1, 0,
                               (struct sockaddr *)&client_address, &addr_len);

            if (len > 0) {
                buffer[len] = '\0';
                std::string msg(buffer);

                if (msg.rfind("DATA:", 0) == 0) {
                    float turn_stick = 0.0f, lr_camera_stick = 0.0f, ud_camera_stick = 0.0f, l_trg_rev = 0.0f, r_trg_acc = 0.0f;
                    int btn_a = 0, btn_b = 0, btn_x = 0, btn_y = 0, l_bmp = 0, r_bmp = 0;

                    std::sscanf(msg.c_str(), "DATA:%f:%f:%f:%d:%d:%d:%d:%d:%d:%f:%f",
                                &turn_stick,
                                &lr_camera_stick,
                                &ud_camera_stick,
                                &btn_a,
                                &btn_b,
                                &btn_x,
                                &btn_y,
                                &l_bmp,
                                &r_bmp,
                                &l_trg_rev,
                                &r_trg_acc);

                    int forward_val = static_cast<int>((r_trg_acc - l_trg_rev) * 50);
                    int turn_val = static_cast<int>(turn_stick * 100); // Left: -1, Right: 1

                    int lr_camera = static_cast<int>(lr_camera_stick * 100);
                    int ud_camera = static_cast<int>(ud_camera_stick * 100);
                    (void)lr_camera; // reserved for camera control
                    (void)ud_camera;

                    // BUTTONS: A B X Y
                    // BRAKE
                    if (btn_a == 1) {
                        stopAllDriveMotors();
                        continue;
                    }

                    // MISC 1
                    if (btn_b == 1) {

                    }

                    // MISC 2
                    if (btn_x == 1) {

                    }

                    // MISC 3
                    if (btn_y == 1) {

                    }

                    // --- STRATEGIC MODE RESOLUTION MIXER ---
                    if (r_bmp == 1) {
                        // STRAFE RIGHT Configuration Request
                        driveMotorPair(LF_FWD, LF_BWD, -50);  // Top Left: Clockwise / Forward
                        driveMotorPair(LR_FWD, LR_BWD, 50);   // Bottom Left: Anti-Clockwise / Backward
                        driveMotorPair(RF_FWD, RF_BWD, -50);  // Top Right: Anti-Clockwise / Backward
                        driveMotorPair(RR_FWD, RR_BWD, 50);   // Bottom Right: Clockwise / Forward
                    }
                    else if (l_bmp == 1) {
                        // STRAFE LEFT Configuration Request
                        driveMotorPair(LF_FWD, LF_BWD, 50);   // Top Left: Anti-Clockwise / Backward
                        driveMotorPair(LR_FWD, LR_BWD, -50);  // Bottom Left: Clockwise / Forward
                        driveMotorPair(RF_FWD, RF_BWD, 50);   // Top Right: Clockwise / Forward
                        driveMotorPair(RR_FWD, RR_BWD, -50);  // Bottom Right: Anti-Clockwise / Backward
                    }
                    else {
                        // STANDARD TANK STEERING CONSTRAINTS
                        if (forward_val == 0 && turn_val == 0) {
                            stopAllDriveMotors();
                        }
                        else {
                            // Declared here so they stay in scope for the clamp and drive calls below
                            int lf_speed = 0, lr_speed = 0, rf_speed = 0, rr_speed = 0;

                            // FORWARD TURNING
                            if (forward_val > 0) {
                                lf_speed = forward_val - turn_val;
                                lr_speed = forward_val + turn_val;
                                rf_speed = forward_val + turn_val;
                                rr_speed = forward_val - turn_val;
                            }
                            // REVERSE TURNING
                            else if (forward_val < 0) {
                                lf_speed = forward_val + turn_val;
                                lr_speed = forward_val - turn_val;
                                rf_speed = forward_val - turn_val;
                                rr_speed = forward_val + turn_val;
                            }
                            // PIVOT IN PLACE (triggers released, stick moved)
                            else {
                                lf_speed = turn_val;
                                lr_speed = turn_val;
                                rf_speed = -turn_val;
                                rr_speed = -turn_val;
                            }

                            lf_speed = std::max(-100, std::min(100, lf_speed));
                            lr_speed = std::max(-100, std::min(100, lr_speed));
                            rf_speed = std::max(-100, std::min(100, rf_speed));
                            rr_speed = std::max(-100, std::min(100, rr_speed));

                            driveMotorPair(LF_FWD, LF_BWD, lf_speed); // Left Front
                            driveMotorPair(LR_FWD, LR_BWD, lr_speed); // Left Rear
                            driveMotorPair(RF_FWD, RF_BWD, rf_speed); // Right Front
                            driveMotorPair(RR_FWD, RR_BWD, rr_speed); // Right Rear
                        }
                    }
                }
            }
        }
    }
    catch (...) {}

    std::cout << "🛑 Shutting down: motors stopped, enable pins OFF" << std::endl;
    stopAllDriveMotors();
    stopEnablePins(enable_pins);
    close(server_fd);
    return 0;
}
