#include <wiringPi.h>

int main() {
    wiringPiSetup();

    pinMode(28, OUTPUT);
    digitalWrite(28, HIGH);

    pinMode(2, OUTPUT);
    digitalWrite(2, HIGH);

    pinMode(24, OUTPUT);
    digitalWrite(24, HIGH);

    delay(2000);

    pinMode(24, OUTPUT);
    digitalWrite(24, LOW);

    pinMode(28, OUTPUT);
    digitalWrite(28, LOW);

    pinMode(2, OUTPUT);
    digitalWrite(2, LOW);

    return 0;
}
