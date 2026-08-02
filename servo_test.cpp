// TEST with servo instead of standard, simple motor. Using PWM with specific ranges

#include <iostream>
#include <stdexcept>
#include <chrono>
#include <thread>
#include <wiringPi.h>
#include <softPwm.h>  // Required for software-driven PWM on standard GPIO pins

class FS5103B_Servo {
private:
    const int pin;
    
    /* 
       For softPwm, we define a total range period of 200 steps (equivalent to 20ms).
       Each step represents exactly 100 microseconds (µs).
       
       FS5103B Pulse Width Math:
       - 600µs (0 degrees)   --> 600 / 100  = 6
       - 1500µs (90 degrees) --> 1500 / 100 = 15
       - 2400µs (180 degrees)--> 2400 / 100 = 24
    */
    const int pulse_0_deg   = 6;   //  600µs
    const int pulse_90_deg  = 15;  // 1500µs
    const int pulse_180_deg = 24;  // 2400µs

public:
    FS5103B_Servo(int wiringPiPin) : pin(wiringPiPin) {
        if (wiringPiSetup() == -1) {
            throw std::runtime_error("Failed to initialize wiringPi configuration.");
        }

        std::cout << "Initializing Software PWM on wiringPi Pin " << pin << "...\n";
        
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);

        // softPwmCreate(pin, initial_value, total_range_period)
        // A range of 200 gives us the required 50Hz frequency frame (20ms)
        if (softPwmCreate(pin, pulse_90_deg, 200) != 0) {
            throw std::runtime_error("Failed to initialize softPwm on the designated pin.");
        }
    }

    void moveTo0Degrees() {
        std::cout << "Moving to 0° [600µs pulse via SoftPWM]\n";
        softPwmWrite(pin, pulse_0_deg);
    }

    void moveTo90Degrees() {
        std::cout << "Moving to 90° (Neutral Center) [1500µs pulse via SoftPWM]\n";
        softPwmWrite(pin, pulse_90_deg);
    }

    void moveTo180Degrees() {
        std::cout << "Moving to 180° [2400µs pulse via SoftPWM]\n";
        softPwmWrite(pin, pulse_180_deg);
    }
};

int main() {
    // Defined explicitly as wiringPi Pin 9 
    // (Physical Board Pin 5 / BCM GPIO 3)
    const int wiringPi_Pin9 = 9; 

    try {
        FS5103B_Servo servo(wiringPi_Pin9);

        while (true) {
            servo.moveTo0Degrees();
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));

            servo.moveTo90Degrees();
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));

            servo.moveTo180Degrees();
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        }
    } 
    catch (const std::exception& e) {
        std::cerr << "Runtime Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
