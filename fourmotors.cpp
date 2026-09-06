#include <wiringPi.h>
#include <softPwm.h>
#include <vector>

// Configure this to GPIO pins of all four motors using std::vector
const std::vector<int> forwards_pins = {23, 24, 1, 16};
const std::vector<int> backwards_pins = {26, 27, 0, 15};
const std::vector<int> enable_pins = {2, 29, 28, 7, 9};

// Create PWM configuration for all pins
void configurePwm(const std::vector<int>& pins) {
    for (int pin : pins) {
        softPwmCreate(pin, 0, 100);  // initialValue=0, range=100
    }
}

// Set all pins passed through to a certain intensity (0: min, 100: max)
void setAllMotors(const std::vector<int>& pins, int intensity) {
    for (int pin : pins) {
        softPwmWrite(pin, intensity);
    }
}

// Stop all PWM on pins
void stopAllMotors(const std::vector<int>& pins) {
    for (int pin : pins) {
        softPwmStop(pin);
    }
}

// Enable all enable pins
void startEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, HIGH);
    }
}

// Disable all enable pins
void stopEnablePins(const std::vector<int>& pins) {
    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}


// Example test code
int main(void) {
    // --- --- INITIAL SETUP --- ---

    // Setup WiringPi
    if (wiringPiSetup() == -1) {
        return 1; // Check if wiringPi setup failed
    }

    // Configure PWM pins for both forward and backward directions
    configurePwm(forwards_pins);
    configurePwm(backwards_pins);

    // Start enable pins
    startEnablePins(enable_pins);

    // --- --- THE MOVEMENT --- ---
    // --- FORWARDS ---

    // Set all motors to max for 5 seconds
    setAllMotors(forwards_pins, 100);
    delay(5000);

    // Stop motors
    stopAllMotors(forwards_pins);
    delay(1000);

    // --- BACKWARDS ---

    // Set all motors to max for 5 seconds
    setAllMotors(backwards_pins, 100);
    delay(5000);

    // Stop motors using stopAllMotors()
    stopAllMotors(backwards_pins);

    // --- --- CLOSING --- ---

    // Stop enable pins
    stopEnablePins(enable_pins);

    return 0;
}
