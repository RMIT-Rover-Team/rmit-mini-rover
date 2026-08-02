#include <wiringPi.h>
#include <softPwm.h>

int main (void) {
    wiringPiSetup();

    // BACKWARDS
    int pin = 13;          // wiringPi pin number
    softPwmCreate(pin, 0, 100);  // initialValue=0, range=100

    softPwmWrite(pin, 20);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 40);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 60);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 80);  // 50% duty cycle
    delay(2000);
    
    softPwmWrite(pin, 100);  // 50% duty cycle
    delay(2000);

    softPwmStop(pin);
    delay(2000);

    // FORWARDS
    pin = 12;          // wiringPi pin number
    softPwmCreate(pin, 0, 100);  // initialValue=0, range=100

    softPwmWrite(pin, 20);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 40);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 60);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 80);  // 50% duty cycle
    delay(2000);
    
    softPwmWrite(pin, 100);  // 50% duty cycle
    delay(2000);

    softPwmStop(pin);
}
