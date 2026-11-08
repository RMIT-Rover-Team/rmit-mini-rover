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

## Wireless communication:
- The controller broadcaster reads the Raspberry Pi connection details from a `.env` file. The env file should look something like this:
```sh
IP=10.142.41.48
PORT=5005
```
  Replace `192.168.1.100` with the Raspberry Pi's address (find it with `ip a` on the Pi). Set `PORT` to the port used by the UDP listener; `5005` matches `src/testing/xbox_udp_listener.py`. The `.env` file is ignored by Git, so each developer should create their own.
- Connect the host and Raspberrypi to the same WiFi network. Configure `xboxcontrol.py` to send signals to the IP of the Raspberry Pi (use `ip a` on the Pi through SSH to find out the ip address - setup wifi using `nmtui`, via SSH). Run `xboxcontrol.py` on the host machine. 
- On the Raspberry Pi, take the `fourmotors_listener.cpp` file, rename it to `control.cpp`, compile it using the following command: `g++ control.cpp -o control -lwiringPi -lpthread` and run using `./control`

## 🎮 The Updated Control Map🕹️ 
### Left Analog Stick (Standard Modes)
- **Push Up / Down:** Linear forward and backward throttle control (0 to 100% proportional speed).
- **Push Left / Right:** Turns or spins the rover on a dime. Diagonal Angles: Standard car-like mixing (blends turning and forward speeds together).
### 🔘 Button Special Features
- **Hold B Button:** Strafe Right ➡️ Moves the entire chassis directly sideways to the right by cross-spinning the wheel tracks at maximum power.
- **Hold X Button:** Strafe Left ⬅️ Moves the entire chassis directly sideways to the left.
- **Tap A Button:** Emergency Handbrake 🛑 Instantly forces all motor variables back to absolute zero and cuts pin power.

## 🖥️ Ground station dashboard
`src/gui/rover_dashboard.py` is one window with the rover diagram and live motor outputs, controller state, telemetry and every camera feed. It replaces the controller broadcaster and the camera listener. See [src/gui/README.md](src/gui/README.md). Try it without the rover:
```sh
python src/gui/rover_dashboard.py --demo
```

It also has an autonomous mode that searches for people, faces them and follows them (press M or Y); see [src/autonomy/README.md](src/autonomy/README.md).
