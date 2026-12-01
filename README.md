# Quadruped Spider Robot

A 12-servo, four-legged spider robot controlled by an Arduino Pro Mini. It can stand, sit, walk forward and backward, turn, wave, and "shake hands". It also has an ultrasonic sensor so it can walk on its own and turn away from obstacles.

Built in the Auotonomous Vehicle Lab (AVL) at a Cal Poly Pomona internship (2026).

![Final robot front view](docs/images/robot_front.jpeg)
![Final robot top view](docs/images/robot_top.jpeg)

---

## Reference project

This project is based on the **[DIY Spider Robot (Quad robot, Quadruped)](https://www.instructables.com/DIY-Spider-RobotQuad-robot-Quadruped/)** on Instructables. We used its mechanical design, leg geometry, and walking gait / inverse kinematics code as our starting point.

Here's how our build is different:

- **Different electrical setup.** In the original, the Pro Mini drives the servos directly. We use a **PCA9685 16-channel PWM servo driver** that talks to the Pro Mini over **I2C**. The Pro Mini only sends target positions, and the PCA9685 makes all 12 servo signals. We rewrote the low-level servo code to match, and added our own calibration tools (see below).
- **Added an ultrasonic sensor.** We wired an **HC-SR04** to the Pro Mini and added an **AUTO mode**: the robot walks forward and turns left whenever something is closer than 15 cm.

---

## Hardware

| Part | Qty | Notes |
| --- | --- | --- |
| Arduino Pro Mini (ATmega328, 5V/16 MHz) | 1 | Main controller |
| PCA9685 16-channel PWM servo driver | 1 | I2C address `0x40` |
| LM2596 DC-DC Buck Converter | 1 | Steps down the voltage for the Arduino and PCA9685 | 
| SG90 Micro servos | 12 | 3 per leg (hip, upper leg, lower leg) |
| HC-SR04 ultrasonic sensor | 1 | Used for obstacle detection |
| USB-to-serial (FTDI) adapter | 1 | For uploading code and the Serial Monitor |
| Venom Fly 30C 2S 1300mAh 7.4V LiPo Battery | 1 | To power the robot |
| 3D printed parts | — | See [3D_parts/](3D_parts/) |

### Wiring

![Wiring](docs/images/wiring_diagram.png)
![Wiring top view](docs/images/wiring_top.jpeg)

| From | To |
| --- | --- |
| Pro Mini `A4` (SDA) | PCA9685 `SDA` |
| Pro Mini `A5` (SCL) | PCA9685 `SCL` |
| Pro Mini pin `2` | HC-SR04 `Trig` |
| Pro Mini pin `3` | HC-SR04 `Echo` |
| Battery XT60 Output `VCC`/`GND` | LM2596 Input `VCC`/`GND` | 
| LM2596 Ouput `VCC`/`GND` | PCA9685 `VCC / `GND` (screw terminal) |
| Pro Mini `VCC` / `GND` | Breadboard `VCC` / `GND` Rails|
| PCA9685 `V+`, `VCC`/`GND` | Breadboard `VCC`/`GND` Rails | 
| HC-SR04 `VCC`/`GND` | Breadboard `VCC`/`GND` Rails | 

**Servo channels on the PCA9685:**

| Leg | Hip | Upper leg | Lower leg |
| --- | --- | --- | --- |
| Front left | 0 | 1 | 2 |
| Front right | 3 | 4 | 5 |
| Back right | 6 | 7 | 8 |
| Back left | 9 | 10 | 11 |

---

## 3D printed parts

The STL files are in [3D_parts/individual_parts/](3D_parts/individual_parts/). The full assembly is [robot_assembly.stl](3D_parts/robot_assembly.stl), and [robot_movement_animation.mp4](3D_parts/robot_movement_animation.mp4) shows robot walk sequence.

An interactive assembly can be viewed [here](https://a360.co/4eHwVor).

![CAD assembly front](docs/images/assembly_front.png)
![CAD assembly top](docs/images/assembly_top.png)

This is an image demonstrating part of the assembly process (completed chassis):
![Assembly in progress](docs/images/assembling.jpeg)

---

## Software

The code is a [PlatformIO](https://platformio.org/) project. Each program has its own environment in [platformio.ini](platformio.ini):

| Environment | File | What it does |
| --- | --- | --- |
| `robot` | [src/spider_robot.cpp](src/spider_robot.cpp) | Main program: walking, turning, gestures, AUTO mode |
| `blink` | [src/testing/blink.cpp](src/testing/blink.cpp) | Checks that the Pro Mini is working |
| `i2c_scan` | [src/testing/i2c_scan.cpp](src/testing/i2c_scan.cpp) | Checks that the PCA9685 shows up on I2C |
| `servo` | [src/testing/servo.cpp](src/testing/servo.cpp) | Tests a single servo through the PCA9685 |
| `center_calibration` | [src/testing/center_calibration.cpp](src/testing/center_calibration.cpp) | Finds the center pulse width for each servo |
| `calibration` | [src/testing/calibration.cpp](src/testing/calibration.cpp) | Steps through each leg and joint to set the rest position |

Build and upload an environment:

```bash
pio run -e robot -t upload
pio device monitor
```

You may need to change `upload_port` in `platformio.ini` to match your serial adapter.

### Calibration

Servos are never mounted exactly at center, so each one needs its own offset before the robot can walk:

1. Upload `calibration` and open the Serial Monitor (9600 baud).
2. For each leg, adjust the joints until the hip points straight out sideways, the upper leg is level, and the lower leg points straight down.
3. Copy the final values into the `centers[]` array at the top of [src/spider_robot.cpp](src/spider_robot.cpp).

### Controls

With the `robot` environment uploaded, open the Serial Monitor at 9600 baud and send one key:

| Key | Action |
| --- | --- |
| `s` | Stand |
| `d` | Sit |
| `f` | Walk forward |
| `b` | Walk backward |
| `l` | Turn left |
| `r` | Turn right |
| `w` | Wave |
| `h` | Shake hands |
| `u` | Print ultrasonic distance |
| `a` | AUTO mode: walk forward and avoid obstacles (any key stops it) |

<!-- TODO (optional): add a GIF or video of the robot walking / avoiding an obstacle -->
![Robot walking](docs/images/walking.gif)

---

## Credits

- Original design and code: [DIY Spider Robot (Quad robot, Quadruped)](https://www.instructables.com/DIY-Spider-RobotQuad-robot-Quadruped/) on Instructables
- PCA9685 library: [robtillaart/PCA9685](https://github.com/RobTillaart/PCA9685_RT)
