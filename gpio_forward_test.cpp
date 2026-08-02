#include <wiringPi.h>
#include <softPwm.h>

int main (void) {
    wiringPiSetup();

    int pin = 12;          // wiringPi pin number
    softPwmCreate(pin, 0, 100);  // initialValue=0, range=100

    softPwmWrite(pin, 30);  // 30% duty cycle
    delay(2000);

    softPwmWrite(pin, 50);  // 50% duty cycle
    delay(2000);

    softPwmWrite(pin, 70);  // 70% duty cycle
    delay(2000);

    softPwmWrite(pin, 90);  // 90% duty cycle
    delay(2000);
    
    softPwmWrite(pin, 100);  // 100% duty cycle
    delay(2000);

    softPwmStop(pin);
}
