# rmit-mini-rover
Hardware interface for the Research Mini Rover project

## Installation
The RaspberryPi requires the libgpiod-dev and gpiod packages, to install
```sh
sudo apt update && sudo apt upgrade
sudo apt install gpiod libgpiod-dev
```

This hardware interface uses the WiringPi library, to install:
```sh 
wget https://github.com/WiringPi/WiringPi/releases/download/v3.19/wiringpi_3.19_arm64.deb
sudo apt install ./wiringpi_3.19_arm64.deb
```
## Compiling
To compile:
```sh
g++ -o gpio_test gpio_test.cpp -l wiringPi
sudo ./gpio_test
```
For the python component:
- Install a python venv
- Install rpi_ws281x
- Run the python venv file in bin folder as sudo
