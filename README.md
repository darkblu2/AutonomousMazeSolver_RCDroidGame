# StarWarsRCDroid_EscapeTheShip

This is our final project for ECE4180 Embedded Systems Design.

<p align="center">
  <img src="Images/finalproject_rcdroid_maze_formatted.png" alt="Maze Layout" height="315">
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <img src="Images/droidsidepic.png" alt="RC Mouse Droid" height="315">
</p>

## Contents

**Project Report**

[Project Description](#project-description) · [Peripherals](#peripherals) · [Issues with the Project](#issues-with-the-project) · [Differences from Similar Projects](#differences-from-similar-projects) · [Future Improvements](#future-improvements)

**Technical Documentation**

[System Implementation](#system-implementation) · [Code Organization](#code-organization) · [Changes from Proposal](#summary-of-changes-from-the-project-proposal) · [Parts List](#parts-list) · [References](#references) · [Use of AI](#use-of-ai)

---

## Project Description

[Maze](#maze) · [Scoring](#scoring)

Our project is a Star Wars-themed Maze game for people to play. A player plays as an RC Mouse Droid that attempts to escape the ship (navigate a maze) while collecting Gems and encountering different terrain (e.g. Icy floors/Burning floors), represented by Blue and Red respectively, detected by an RGB sensor. These terrain conditions affect the movement of the droid, providing a penalty or advantage depending on the path they take to the exit. Bumping into walls will incur a penalty to their score.

The user can play this game via a Nav switch or the website, where they can send commands with direction and time e.g. `F2` to move forward for 2 seconds. They can also see how many Gems they collected, time taken, revealed digits of the exit code and scores. Additionally, an LCD screen displays the game status, current score and high score of the players, and a Buzzer plays sounds based on different game events. The volume of the Speaker can be turned up or down by a Potentiometer.

Finally, there is also an Autonomous mode of this game mimicking a “cheat code” where we use DFS to traverse and map the maze walls and Dijkstra's algorithm to find the shortest path to the exit. This shows the optimal shortest path a player could have taken based on the mapped maze. The Autonomous mode is designed to map different configurations of the 5 x 5 grid without requiring a predefined wall map. Its ability to find and traverse the shortest path depends on the accuracy of the mapping and physical movement of the droid. After mapping, the droid is manually repositioned at the starting tile to traverse the shortest path.

The high scores are saved in Non-Volatile Memory on the droid. During development, we also wrote a digit of the 4-digit exit code and its position to the Non-Volatile Memory of the RFID tags. In the integrated game, the UID of each tag is read to identify the Gem and determine whether it has already been collected. The controller uses the corresponding Gem index to reveal a digit of the exit code.

The player must collect all four Gems before detecting the exit RFID tag, and then enter the correct exit code using the Capacitive Touch Keypad on the Player Controller. The controller checks the entered code and sends confirmation and the elapsed time to the droid, which determines whether the requirements for awarding the exit bonus have been met.

### Maze

The maze consists of a 5 x 5 grid with each tile measuring approximately 31 cm. RFID Gems and different colored terrain tiles are placed throughout the maze.

The objective is to collect the Gems and successfully navigate the maze and exit by entering the correct exit code.

### Scoring

| Event | Points |
| --- | ---: |
| `PER UNIQUE GEM` (before detecting the exit) | +100 |
| `SUCCESSFUL EXIT` (all Gems collected, exit RFID tag detected and correct code entered) | +500 |
| `WALL BUMP` (new wall detection within the collision threshold) | -20 |
| `TIME TAKEN < 45 s` | +400 |
| `45 s <= TIME TAKEN < 90 s` | +300 |
| `90 s <= TIME TAKEN < 135 s` | +200 |
| `135 s <= TIME TAKEN < 180 s` | +100 |

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Peripherals

[ESP32-S3 (1) - RC Mouse Droid](#esp32-s3-1---rc-mouse-droid) · [ESP32-S3 (2) - Player Controller](#esp32-s3-2---player-controller) · [ESP32-C6 - Telemetry, Debugging and Testing](#esp32-c6---telemetry-debugging-and-testing)

Our project consists of two ESP32-S3s and one ESP32-C6. The two ESP32-S3s are used for the RC Mouse Droid and the Player Controller, which also incorporates the Exit Station functionalities. The ESP32-C6 is used for telemetry, debugging and testing.

### ESP32-S3 (1) - RC Mouse Droid

Responsible for motor control, sensor readings, Gem and terrain detection, scoring and autonomous navigation.

| Peripheral | Interface | Description |
| --- | --- | --- |
| **Time of Flight Sensors (VL53L0X) x3** | I2C | Measures distances to the front, left and right walls for collision detection, alignment and DFS maze mapping. |
| **IMU (ICM-20948)** | I2C | Integrates bias-corrected angular velocity readings to estimate heading and perform rotational corrections. |
| **RGB Color Sensor (APDS-9960)** | I2C | Detects Icy (Blue) and Burning (Red) terrain. In Manual mode, Blue triggers a 1s speed boost and Red stops the droid for 5s. |
| **RFID Reader (MFRC522) and RFID Tags** | SPI | Reads RFID tag UIDs to identify Gems, prevent duplicate collection, reveal exit code digits and detect the exit. |
| **DC Motors (DG01D) x2** | GPIO and PWM through motor driver | Implements drive for movement, rotations and heading corrections using experimentally calibrated speeds and durations. |
| **Motor Driver (TB6612FNG)** | GPIO and PWM | Independently controls the direction and speed of both motors. PWM ramping is used to reduce sudden movements when stopping. |
| **Non-Volatile Storage (NVS)** | Flash memory | Stores the high score and retains it across resets and power cycles. |

### ESP32-S3 (2) - Player Controller

Responsible for user inputs, wireless movement commands, game information, sound and display feedback, website hosting and exit code validation.

| Peripheral | Interface | Description |
| --- | --- | --- |
| **5-Way Navigation Switch** | GPIO and interrupts | Controls forward, backward, left and right movement. |
| **Pushbutton** | GPIO interrupt | Detects press duration. A short press initiates Autonomous mode and a long press resets the game. |
| **LCD Screen (240 x 240 ST7789 TFT)** | SPI | Displays the current score, high score, elapsed time, game status and exit code validation. |
| **Buzzer/Speaker** | PWM | Generates droid sounds and game event feedback using different PWM frequencies. |
| **Potentiometer** | ADC | Maps analog voltage readings to PWM duty cycle to adjust the volume of the Speaker. |
| **RGB LED** | Onboard RGB LED | Indicates gameplay (Green), collisions (Red), Burning terrain (Orange), Icy terrain (Blue) and successful escape (Flashing Green). |
| **Capacitive Touch Keypad (MPR121)** | I2C | Detects capacitive touch inputs for exit code entry. The controller validates the code and sends confirmation and elapsed time to the droid. |
| **Wi-Fi Access Point and Website** | Wi-Fi | Allows the player to send timed movement commands and view Gems collected, elapsed time, revealed exit code digits and scores. |

### ESP32-C6 - Telemetry, Debugging and Testing

Used exclusively during testing and is not required for gameplay.

| Component | Interface | Description |
| --- | --- | --- |
| **ESP32-C6** | ESP-NOW and USB Serial | Receives wireless telemetry from the fully battery-powered droid and prints it to the Serial Monitor on a computer. |
| **Python Logging Script** | USB Serial (pySerial) | Records timestamped sensor readings, navigation decisions, collisions and heading corrections for debugging and evaluating calibration techniques. |

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## System Implementation

[Wireless Communication - ESP-NOW](#wireless-communication---esp-now) · [Autonomous Navigation](#autonomous-navigation) · [Code Organization](#code-organization)

### Wireless Communication - ESP-NOW

ESP-NOW is used for wireless communication between the two ESP32-S3s without requiring an external Wi-Fi router. It was also used to transmit telemetry to the ESP32-C6 during testing.

| Sender | Receiver | Information |
| --- | --- | --- |
| Player Controller (ESP32-S3) | RC Mouse Droid (ESP32-S3) | Movement commands, Autonomous start and reset commands, correct exit code confirmation and elapsed game time |
| RC Mouse Droid (ESP32-S3) | Player Controller (ESP32-S3) | Distance readings, terrain, scores, Gems collected, collisions and exit status |
| RC Mouse Droid (ESP32-S3) | Telemetry Receiver (ESP32-C6) | Debugging and navigation telemetry during testing |

The Player Controller also hosts a Wi-Fi Access Point for the website.

### Autonomous Navigation

The autonomous navigation of the droid is divided into two main stages.

#### Depth-First Search (DFS)

The maze is represented as a 5 x 5 grid, with arrays storing information regarding:

- Presence of walls in each direction.
- Confirmed open passages between tiles.
- Whether a tile has been visited.

The droid also tracks its estimated row, column and heading.

Initially, information regarding the internal walls of the maze is unknown to the droid. The droid uses the three Time of Flight sensors to detect surrounding walls and determine which neighboring tiles are accessible.

DFS uses a stack to explore accessible tiles, map the maze and backtrack from dead ends until the goal tile is reached. The droid also uses the IMU to estimate its heading and perform corrections when it deviates from its intended orientation.

#### Dijkstra's Algorithm

Following exploration, Dijkstra's algorithm uses a priority queue to determine the shortest path from the starting tile to the exit through confirmed open passages between visited tiles. Each edge has a cost of one, minimizing the number of tiles traversed within the mapped portion of the maze.

The droid waits for 20 seconds to allow us to physically reposition it at the starting tile, after which it attempts to traverse only the tiles required by the shortest path.

This mode is intended to show the player the shortest path they could have taken based on the mapped maze.

### Code Organization

| File | Description |
| --- | --- |
| [ControllerCode/sender.ino](ControllerCode/sender.ino) | Player Controller code, including the Nav switch, website, LCD, keypad, sound and wireless communication. |
| [DroidCode/manual.ino](DroidCode/manual.ino) | Main RC Mouse Droid code, including sensor readings, motor control, scoring and Manual mode. |
| [DroidCode/autonomous.ino](DroidCode/autonomous.ino) | Autonomous navigation, DFS mapping, Dijkstra's algorithm and heading correction. |
| [TelemetryTesting/c6python.ino](TelemetryTesting/c6python.ino) | ESP32-C6 wireless telemetry receiver used during testing. |
| [TelemetryTesting/collect.py](TelemetryTesting/collect.py) | Python script used to collect timestamped telemetry for debugging and calibration. |
| [TelemetryTesting](TelemetryTesting) | Individual peripheral testing and telemetry programs. |
| [Testing](Testing) | Earlier versions of the code, experimental calibration techniques, sensor data and telemetry logs. |

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Issues with the Project

[Motor Calibration and Movement](#motor-calibration-and-movement) · [Heading Estimation and Correction](#heading-estimation-and-correction) · [Autonomous Navigation](#autonomous-navigation-1) · [Debugging](#debugging)

### Motor Calibration and Movement

One of the main issues we encountered was getting the droid to consistently move straight and rotate by the intended angle.

Since the DC motors do not have encoders, we had to experimentally determine the PWM values and movement durations. As our droid was fully battery powered, the batteries would periodically drain, affecting its movement and requiring us to recalibrate the PWM values or replace the batteries and recalibrate.

Additionally, immediately stopping the motors caused the droid to overshoot in one direction while traversing in a straight line, affecting its alignment. We implemented PWM ramping when stopping the motors to reduce this effect, although it did not completely eliminate the issue.

### Heading Estimation and Correction

We initially used the Time of Flight sensors alone to assist in correcting the alignment of the droid. However, the individual sensors gave different readings at the same physical distance, making it difficult to estimate our heading and map the walls consistently. We used a dead end of the maze to calibrate the sensors. We later added an IMU, integrating angular velocity readings over time to estimate the heading of the droid, and implemented gyroscope bias calibration and heading correction using small rotational pulses.

However, following collisions, the estimated angular deviation was sometimes significantly greater than the actual physical deviation. For example, during one test, the telemetry indicated a deviation of approximately 40 degrees, while the observed physical deviation was approximately 10 degrees. We experimented with different pulse durations, correction gains and settling times to reduce overcorrection.

### Autonomous Navigation

The accuracy of DFS mapping and shortest-path traversal depended on the droid consistently reaching the intended tile and orientation. Small errors accumulated over multiple movements, and correcting its heading did not necessarily correct its physical position within a tile. As a result, complete autonomous traversal was not consistently successful during testing.

### Debugging

To assist with debugging, we transmitted telemetry wirelessly to the ESP32-C6 and used Python scripts to collect timestamped sensor readings, navigation decisions, collisions and heading corrections. This allowed us to compare the behavior reported by the software with the physical movement of the droid and iteratively evaluate different calibration techniques.

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Differences from Similar Projects

Our project is similar to traditional Micromouse projects, which involve autonomously navigating and mapping a maze to determine the shortest path to a destination. However, unlike traditional maze-solving robots, our droid incorporates manual navigation through a physical controller or website, RFID Gem collection, terrain-dependent movement, collision penalties, a scoring system with persistent high scores and exit code validation. Autonomous mode serves as a "cheat code" that demonstrates the shortest path the player could have taken based on the mapped maze.

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Future Improvements

Given more time and resources, we would use distance sensors with more consistent and accurate readings, wheels with better traction and DC motors with built-in encoders to improve movement accuracy and reduce the need for repeated calibration.

We would also implement multithreading by utilizing both cores of the ESP32-S3 to allow concurrent sensor sampling, motor control and wireless communication, improving the responsiveness of the system.

We would incorporate real-time maze visualization on the website, allowing the player to observe the detected walls, explored tiles and position of the droid as it maps the maze. Beyond gameplay, this system could be adapted for real-world safety applications, such as remotely exploring hazardous or inaccessible environments, detecting obstacles and mapping unfamiliar surroundings without requiring human presence.

Finally, we would make Autonomous navigation faster by reducing unnecessary stops, optimizing sensor sampling and heading corrections, implementing more efficient 180-degree turns and allowing continuous movement through consecutive tiles. We would also incorporate terrain and turning costs into Dijkstra's algorithm to determine the fastest path rather than just the shortest path.

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Summary of Changes from the Project Proposal

We made several changes to the peripherals and system architecture throughout the development of our project based on the functionalities we needed and the issues we encountered during testing.

| Project Proposal | Final implementation |
| --- | --- |
| Separate ESP32-S3 Player Controller and ESP32-C6 Exit Station | Combined the Player Controller and exit code entry functionalities on one ESP32-S3. The ESP32-C6 was repurposed for wireless telemetry and debugging. |
| SparkFun M6E Nano RFID Reader | MFRC522 (RC522) RFID Reader communicating over SPI. |
| Two Time of Flight sensors in our initial parts list | Three VL53L0X sensors positioned at the front, left and right of the droid for wall detection, mapping and alignment. |
| Two TCS34725 RGB sensors in our initial parts list | One APDS-9960 RGB sensor for terrain detection. |
| Initial alignment techniques using ToF sensors | Added the ICM-20948 IMU during testing to estimate the heading and perform rotational corrections. |

Combining the functionalities of the original Player Controller and Exit Station allowed us to use the same LCD, Capacitive Touch Keypad and Speaker for gameplay and exit code entry. This also allowed us to use the ESP32-C6 separately to collect telemetry while testing the fully battery-powered droid without connecting it directly to a computer.

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Parts List

- ESP32-S3 x2
- ESP32-C6
- MPR121 Capacitive Keypad
- [Mini DC Motors (DG01D) x2](https://www.sparkfun.com/hobby-gearmotor-140-rpm-pair.html)
- [Motor Driver TB6612FNG](https://www.sparkfun.com/sparkfun-motor-driver-dual-tb6612fng-1a.html)
- 5-Way Navigation Switch
- Time of Flight Sensor VL53L0X x3
- APDS-9960 RGB Color Sensor x1
- ICM-20948 IMU
- ST7789 TFT LCD (240 x 240)
- Onboard RGB LEDs
- Potentiometer
- Speaker
- PushButtons
- MFRC522 (RC522) RFID Reader
- RFID Tags (four Gem tags and one exit tag used in the game)
- Batteries, wheels, chassis, breadboards and jumper wires

### 3D Print Files

- [Mouse Droid Chassis Extension](https://www.thingiverse.com/thing:4899855)
- [Mouse Droid](https://www.thingiverse.com/thing:1210667)

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## References

### Hardware and Arduino Libraries

- [Adafruit VL53L0X Time of Flight Sensor Library](https://github.com/adafruit/Adafruit_VL53L0X)
- [Adafruit ICM20X Library (ICM-20948 IMU)](https://github.com/adafruit/Adafruit_ICM20X)
- [SparkFun APDS-9960 RGB Sensor Library](https://github.com/sparkfun/SparkFun_APDS-9960_Sensor_Arduino_Library)
- [MFRC522 RFID Arduino Library](https://github.com/miguelbalboa/rfid)
- [SparkFun TB6612FNG Motor Driver Hookup Guide](https://learn.sparkfun.com/tutorials/tb6612fng-hookup-guide)
- [Adafruit MPR121 Capacitive Touch Sensor Library](https://github.com/adafruit/Adafruit_MPR121)
- [Adafruit ST7735 and ST7789 Display Library](https://github.com/adafruit/Adafruit-ST7735-Library)
- [Adafruit GFX Graphics Library](https://github.com/adafruit/Adafruit-GFX-Library)
- [SparkFun TB6612FNG Arduino Library](https://github.com/sparkfun/SparkFun_TB6612FNG_Arduino_Library)
- [HC-SR04 Arduino Library](https://github.com/d03n3rfr1tz3/HC-SR04)

### ESP32 Communication and Peripheral Documentation

- [Espressif ESP-NOW Programming Guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/network/esp_now.html)
- [Arduino-ESP32 Wi-Fi API](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/wifi.html)
- [Arduino-ESP32 GPIO and Interrupts](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html)
- [Arduino-ESP32 I2C](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/i2c.html)
- [Arduino-ESP32 SPI](https://docs.espressif.com/projects/arduino-esp32/en/latest/libraries/spi.html)
- [Arduino-ESP32 LEDC (PWM)](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html)
- [Arduino-ESP32 ADC](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/adc.html)
- [Arduino-ESP32 Preferences (Non-Volatile Storage)](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/preferences.html)

### Maze, Algorithms and Telemetry

- [Maze Layout - Mazes Simple Puzzle Five](https://www.mazes.ws/mazes-simple-puzzle-five.htm)
- [Depth-First Search](https://cp-algorithms.com/graph/depth-first-search.html)
- [Dijkstra's Algorithm](https://cp-algorithms.com/graph/dijkstra.html)
- [pySerial Documentation](https://pyserial.readthedocs.io/en/stable/shortintro.html)

<p align="right"><a href="#contents">Back to Contents ↑</a></p>

## Use of AI

We used ChatGPT and Claude throughout the development of this project to assist in generating, modifying and integrating code for the ESP32s, implementing the website and autonomous navigation algorithms, debugging and exploring different calibration techniques. AI was used to assist in generating Python scripts, analyzing telemetry collected during physical testing. AI was also used in the README report for formatting and description.

<p align="right"><a href="#contents">Back to Contents ↑</a></p>
