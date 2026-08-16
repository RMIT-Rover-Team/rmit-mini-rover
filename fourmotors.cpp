#include <wiringPi.h>
#include <softPwm.h>

// Configure this to GPIO pins of all four motors
int pins[] = {14, 15, 16, 17};

// Create PWM configuration for all pins
void configurePwm(std::array<int> pins) {
    for (int pin : pins) {
        softPwmCreate(pin, 0, 100);  // initialValue=0, range=100
    }
}

// Set all pins passed through to certain intensity (0: min, 100: max)
void setAllMotors(std::array<int> pins, std::int intensity) {
    for (int pin : pins) {
        softPwmWrite(pin, intensity);
    }
}

// Stop all PWM on pins
void stopAllMotors(std::array<int> pins) {
    for (int pin : pins) {
        softPwmStop(pin);
    }
}

// Example tet code
int main (void) {
    // Setup WiringPi
    wiringPiSetup();

    // Configure PWM pins
    configurePwm();

    // Set all motors to max for 5 seconds
    setAllMotors(pins, 100);
    delay(5000)

    // Stop motors (can also use stopAllMotors() )
    setAllMotors(pins, 0);
}