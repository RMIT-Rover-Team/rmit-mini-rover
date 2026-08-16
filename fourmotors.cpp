#include <wiringPi.h>
#include <softPwm.h>
#include <array>

// Configure this to GPIO pins of all four motors using std::array with a fixed size of 4
const std::array<int, 4> forwards_pins = {14, 15, 16, 17};
const std::array<int, 4> backwards_pins = {18, 19, 20, 21};

// Create PWM configuration for all pins
void configurePwm(const std::array<int, 4>& pins) {
    for (int pin : pins) {
        softPwmCreate(pin, 0, 100);  // initialValue=0, range=100
    }
}

// Set all pins passed through to a certain intensity (0: min, 100: max)
void setAllMotors(const std::array<int, 4>& pins, int intensity) {
    for (int pin : pins) {
        softPwmWrite(pin, intensity);
    }
}

// Stop all PWM on pins
void stopAllMotors(const std::array<int, 4>& pins) {
    for (int pin : pins) {
        softPwmStop(pin);
    }
}

// Example test code
int main(void) {
    // Setup WiringPi
    if (wiringPiSetup() == -1) {
        return 1; // Check if wiringPi setup failed
    }

    // Configure PWM pins for both forward and backward directions
    configurePwm(forwards_pins);
    configurePwm(backwards_pins);

    // --- FORWARDS ---

    // Set all motors to max for 5 seconds
    setAllMotors(forwards_pins, 100);
    delay(5000);

    // Stop motors
    setAllMotors(forwards_pins, 0);
    delay(1000);

    // --- BACKWARDS ---

    // Set all motors to max for 5 seconds
    setAllMotors(backwards_pins, 100);
    delay(5000);

    // Stop motors using stopAllMotors()
    stopAllMotors(backwards_pins);

    return 0;
}
