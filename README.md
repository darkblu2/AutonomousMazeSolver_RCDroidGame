# StarWarsRCDroid_EscapeTheShip
This is our final project for ECE4180 Embedded Systems Design.

### Project Description

Our project is a Star-Wars themed Maze game for people to play. A player plays as a RC Mouse Droid that attempts to escape the ship (navigate a maze) while collecting Gems encountering different terrain (e.g. Icy floors/Burning floors), represented by Blue or Red, detected by an RGB sensor. These terrain conditions affect the movement of the droid, providing a penality or advantage depending on the path they take to the exit. Bumping into walls will incur a penalty to their score. 

The user can play this game via a Nav switch or the website, where they can send commands with direction and time e.g. `F2` to move forward for 2 seconds. They can also see how many Gems they collected, time taken, exit code of the game play and ending scores. Additionally, an LCD screen displays a game status, current score and high score of the players, and a Buzzer plays sounds based on different game events. The volume of the Speaker can be turned up or down by a Potentiometer. 

Finally, there is also an Autonomous mode of this game mimicking a “cheat code” where we use DFS to traverse and map the maze walls and Dijkstra's algorithm to find the shortest path to the exit. This shows the optimal shortest path a player could have taken based on the mapped maze. The Autonomous mode maps the maze and calculates the shortest path in any configuration of the 5x5 grid. After mapping, the droid is manually repositioned at the starting tile to traverse the shortest path.

The high scores are saved in Non-Volatile Memory. The RFID tags were written to in Non-Volatile Memory as well to store a sigit of the 4-digit exit code as well as position, and the UID is read to determine whether or not this Gem has been collected.

### Scoring

| Event | Points |
| --- | --- |
| `PER GEM` | +100 |
| `EXIT DETECTED` | +100 |
| `WALL BUMP` | -20 |
| `TIME TAKEN < 3 MIN` | Varied +x points based on how little time the player took |

### Maze

<img src="Images/finalproject_rcdroid_maze_formatted.png" alt="Maze Layout" width="315" height="315">

The maze consists of a 5 x 5 grid with each tile measuring approximately 31 cm. RFID Gems and different colored terrain tiles are placed throughout the maze.

The objective is to collect the Gems and successfully navigate the maze and exit by entering the correct exit code.

### Peripherals

Our project consists of 2 ESP32-S3s and one ESP32C6, each responsible for different functionalities of the game. These are the RC Mouse Droid, the Player Controller, and telemetry debugginh/testing respectively.

## ESP32-S3 (1) - RC Mouse Droid

This ESP32-S3 is responsible for controlling the movement of the droid, collecting sensor readings, detecting Gems and terrain, calculating scores and executing the autonomous navigation algorithms.

#### Time of Flight Sensors (VL53L0X) x3

- **Interface:** I2C
- **Purpose:** Wall detection, collision detection, maze mapping and alignment of the droid.

Three Time of Flight sensors are positioned at the front, left and right sides of the droid to obtain distance measurements from the surrounding walls.

The sensors have the following purposes:

- The front sensor detects walls in front of the droid to determine whether it can continue moving forward or whether it is approaching a collision.
- The left and right sensors detect walls on either side of the droid and assist in determining whether the droid is aligned within the maze.
- During Autonomous mode, the readings from all three sensors are used to determine the presence or absence of walls surrounding each tile and determine which neighboring tiles the droid can traverse.
- During gameplay, distance thresholds are used to detect collisions and apply a penalty to the player's score.

#### Inertial Measurement Unit (ICM-20948)

- **Interface:** I2C
- **Purpose:** Estimating the orientation of the droid and correcting rotational errors.

The gyroscope of the IMU is used to obtain angular velocity measurements about the Z-axis, corresponding to the rotation of the droid on the floor of the maze.

The gyroscope is initially calibrated while the droid is stationary to obtain its bias. The bias is subtracted from subsequent angular velocity measurements, which are integrated over time to estimate the angular displacement of the droid.

This allows us to:

- Estimate the current heading of the droid.
- Determine whether the droid has rotated by the intended angle when performing a turn.
- Determine how far the droid has deviated from its intended heading.
- Apply small rotational pulses to the motors to correct its orientation.

The IMU is particularly important during Autonomous mode, where errors in the orientation of the droid can accumulate as it traverses multiple tiles.

#### RGB Color Sensor (TCS34725)

- **Interface:** I2C
- **Purpose:** Detecting different terrain conditions within the maze.

The RGB sensor obtains Red, Green, Blue and Clear channel readings from the surface underneath the droid.

These readings are used to classify the current tile into one of three terrain types:

| Terrain | Detected Color | Effect |
| --- | --- | --- |
| Normal | Uncolored | Normal motor speed |
| Icy | Blue | Increased motor speed to mimic skidding |
| Burning | Red | Reduced motor speed |

The detected terrain is used to modify the PWM values supplied to the motors, changing the movement of the droid.

During Autonomous mode, the detected terrain type can also be stored in the corresponding tile of the maze representation.

#### RFID Reader (MFRC522)

- **Interface:** SPI
- **Purpose:** Detecting and collecting Gems and obtaining the exit security code.

RFID tags are placed throughout the maze to represent collectible Gems.

When the droid approaches a Gem, the RFID reader reads the UID of the tag to identify it. The UID is used to determine whether the Gem has already been collected to prevent the player from repeatedly collecting points from the same Gem.

The RFID tags also contain data associated with the exit security code, including a digit and its corresponding position in the code.

Collecting a new Gem:

- Increases the player's score by 100 points.
- Updates the number of Gems collected.
- Provides information required to obtain the exit security code.

The RFID reader is mounted towards the front left of the droid, which was accounted for when determining the placement of Gems within the maze.

#### DC Motors (DG01D) x2

- **Control:** PWM and GPIO through the motor driver
- **Purpose:** Providing movement and rotation of the droid.

Two DC motors are used to implement differential drive.

The direction and speed of each motor can be independently controlled, allowing the droid to:

- Move forward and backward.
- Rotate left and right.
- Perform 90-degree and 180-degree turns during Autonomous mode.
- Apply small rotational corrections to its heading.
- Change its movement speed based on the detected terrain.

Since the motors do not have encoders, PWM values and movement durations were experimentally calibrated to determine the time required to traverse a tile or perform a turn.

#### Motor Driver (TB6612FNG)

- **Interface:** GPIO and PWM
- **Purpose:** Controlling the direction and speed of the two DC motors.

The motor driver receives digital direction signals and PWM signals from the ESP32-S3 and supplies the necessary current to drive the two DC motors.

The direction signals determine the direction of rotation of each motor, while the PWM duty cycle determines the power supplied to the motors.

The motor driver allows us to independently control both motors, implement different terrain effects, and perform the movements and corrections required during Autonomous mode.

PWM ramping is also used when stopping the motors to reduce the sudden changes in movement that affect the alignment of the droid.

#### Non-Volatile Storage (NVS)

- **Purpose:** Preserving the high score across different game sessions.

The internal Non-Volatile Storage of the ESP32-S3 is used to store the highest score achieved by a player.

When a player obtains a new high score, the stored value is updated. This allows the high score to be retrieved even after the ESP32-S3 has been reset or powered off.

## ESP32-S3 (2) - Player Controller

This ESP32-S3 is responsible for obtaining user inputs, sending movement commands to the droid, displaying information about the game and providing auditory and visual feedback.

#### 5-Way Navigation Switch

- **Interface:** Digital GPIO
- **Purpose:** Manually controlling the movement of the droid.

The Nav switch provides five different inputs corresponding to the four directions and the center button.

The directional inputs are used to send forward, backward, left and right movement commands to the droid over ESP-NOW.

The center button is used to initiate gameplay.

#### Pushbutton

- **Interface:** GPIO Interrupt
- **Purpose:** Switching gameplay modes and resetting the game.

A separate Pushbutton is used to perform two different functions depending on the duration for which it is pressed.

- A short press switches between Manual and Autonomous modes.
- A long press resets the current game.

Interrupts are used to detect changes in the state of the Pushbutton, and the duration of the press is used to determine which action should be performed.

#### LCD Screen

- **Purpose:** Displaying information about the game to the player.

The LCD receives game information from the ESP32-S3 on the droid through wireless communication.

It displays information such as:

- Current score.
- High score.
- Current game status.
- Successful or unsuccessful escape.

This allows the player to obtain information about the game without having to connect to the website.

#### Buzzer/Speaker

- **Interface:** PWM
- **Purpose:** Providing auditory feedback to the player.

The Buzzer is used to generate Star Wars-inspired droid communication sounds and sounds corresponding to different game events.

Different PWM frequencies are used to produce different tones, while the PWM duty cycle is varied to adjust the volume of the sound.

This provides auditory feedback to the player and contributes to the Star Wars theme of the game.

#### Potentiometer

- **Interface:** ADC
- **Purpose:** Adjusting the volume of the Buzzer.

The analog voltage obtained from the Potentiometer is read using the ADC of the ESP32-S3.

The ADC reading is mapped to a PWM duty cycle used to control the Buzzer, allowing the player to increase or decrease the volume of the sound effects.

#### RGB LED

- **Purpose:** Providing visual feedback corresponding to different game events.

Different colors are used to represent different states of the game.

| Color | Game State |
| --- | --- |
| Green | Game in progress |
| Red | Wall collision |
| Orange | Burning terrain detected |
| Blue | Icy terrain detected |
| Flashing Green | Successful escape |

This allows the player to quickly identify game events without having to continuously look at the LCD or website.

#### Wi-Fi Access Point and Website

- **Interface:** Wi-Fi
- **Purpose:** Providing an alternative interface to play the game.

The ESP32-S3 hosts a Wi-Fi Access Point that the player can connect to in order to access the website.

The website allows the player to:

- Send movement commands to the droid.
- Specify the direction and duration of movement, e.g. `F2` to move forward for 2 seconds.
- View the number of Gems collected.
- View the time taken.
- View the exit security code.
- View the player's score and high score.

The website allows the game to be played without requiring the physical Nav switch.

## ESP32-S3 (3) - Exit Station

This ESP32-S3 is responsible for obtaining and validating the security code entered by the player to escape the ship.

#### Capacitive Touch Keypad (MPR121)

- **Interface:** I2C
- **Purpose:** Allowing the player to enter the exit security code.

The MPR121 detects changes in capacitance when the player touches the corresponding electrodes on the keypad.

These touch inputs are processed by the ESP32-S3 to obtain the digits entered by the player.

Once the security code has been entered, it is compared against the correct exit security code.

The result of the validation is communicated wirelessly to the other ESP32-S3s to update the game status.

#### LCD Screen

- **Purpose:** Displaying instructions and feedback at the exit station.

The LCD displays information regarding the security code entry process and whether the code entered by the player is correct or incorrect.

#### Buzzer/Speaker

- **Interface:** PWM
- **Purpose:** Providing auditory feedback at the exit station.

The Buzzer produces sounds corresponding to interactions with the exit station and the result of the security code validation.

### Wireless Communication - ESP-NOW

ESP-NOW is used to communicate between the ESP32-S3s without requiring an external Wi-Fi router.

The ESP32-S3s communicate different types of information depending on their functionality:

| Sender | Receiver | Information |
| --- | --- | --- |
| Player Controller | RC Mouse Droid | Movement commands, gameplay mode and reset commands |
| RC Mouse Droid | Player Controller | Scores, Gems collected, terrain, collisions and game status |
| Exit Station | RC Mouse Droid | Security code validation and exit status |

This allows the three ESP32-S3s to operate as separate embedded systems while sharing information necessary for the game.

### Embedded Systems Concepts Used

| Concept | Application in Project |
| --- | --- |
| GPIO | Nav switch, Pushbuttons and motor direction control |
| Interrupts | Short and long Pushbutton press detection |
| PWM | DC motor speed control and Buzzer frequency and volume control |
| ADC | Reading the Potentiometer to adjust volume |
| I2C | Communication with ToF sensors, IMU, RGB sensor and capacitive keypad |
| SPI | Communication with the RFID reader |
| ESP-NOW | Wireless communication between the ESP32-S3s |
| Wi-Fi | Hosting the website for controlling the droid |
| Non-Volatile Memory | High score storage and RFID tag data |
| Timers | Movement duration, elapsed game time and sensor sampling |

### Autonomous Navigation

The autonomous navigation of the droid is divided into two main stages.

#### Depth-First Search (DFS)

The maze is represented as a 5 x 5 grid, where each tile stores information regarding:

- Row and column of the tile.
- Presence or absence of walls in each direction.
- Terrain type.
- Whether the tile has been explored.
- Whether a Gem is present.

Initially, information regarding the walls and terrain of the maze is unknown to the droid.

The droid uses the three Time of Flight sensors to detect surrounding walls and determine which neighboring tiles are accessible. DFS is used to explore these tiles and construct a representation of the maze based on the sensor readings.

The droid also uses the IMU to estimate its heading and perform corrections when it deviates from its intended orientation.

#### Dijkstra's Algorithm

Once the maze has been mapped, Dijkstra's algorithm is used to determine the shortest path from the starting tile to the exit based on the information collected during DFS.

The droid waits for approximately 20 seconds to allow us to physically reposition it at the starting tile, after which it attempts to traverse only the tiles required by the shortest path.

This mode is intended to show the player the shortest path they could have taken to escape the ship.

### Issues with the Project

#### Motor Calibration and Movement

One of the main issues we encountered was getting the droid to consistently move straight and rotate by the intended angle.

Since the DC motors do not have encoders, we had to experimentally determine the PWM values which since our droid was fullt battery powered, meant that the batteries would periodically drain and we would need to recalibrate the PWM values over time or replace the batteries and recalibrate.

Additionally, immediately stopping the motors caused the droid to overshoot in one direction while traversing in a straight line, affecting its alignment. We implemented PWM ramping when stopping the motors to reduce this effect, although it did not completely eliminate the issue.

#### Heading Estimation and Correction

We initially used the Time of Flight sensors alone to assist in correcting the alignment of the droid. Which is why we encountered difficulty in estimating our heading and mapping the walls since our Time of Flight sensors that variable readings based on the same distances for each sensor. Therefore, we calibrated this using a deadend of the maze. We later added an IMU to use angular velocity readings and integrate them over time to estimate the heading of the droid. We implemented gyroscope bias calibration and heading correction using small rotational pulses.

However, following collisions, the estimated angular deviation was sometimes significantly greater than the actual physical deviation. For example, during one test, the telemetry indicated a deviation of approximately 40 degrees, while the observed physical deviation was approximately 10 degrees. We experimented with different pulse durations, correction gains and settling times to reduce overcorrection.

#### Debugging

To assist with debugging, we developed serial telemetry and Python scripts to collect timestamped sensor readings, navigation decisions, collisions and heading corrections. This allowed us to compare the behavior reported by the software with the physical movement of the droid and iteratively evaluate different calibration techniques.

### Parts List

- ESP32-S3 x2
- ESP32-C6
- MPR121 Capacitive Keypad
<img width="250" height="250" alt="image" src="https://github.com/user-attachments/assets/3bf21612-0d6e-4ddf-a04d-ead1b802f6e1" />

- Mini DC Motors - https://www.sparkfun.com/hobby-gearmotor-140-rpm-pair.html
<img width="250" height="250" alt="image" src="https://github.com/user-attachments/assets/695ae8ea-7cae-401b-bbf6-de37525caee8" />

- Motor Driver TB6612FNG - https://www.sparkfun.com/sparkfun-motor-driver-dual-tb6612fng-1a.html
<img width="250" height="250" alt="image" src="https://github.com/user-attachments/assets/d4f2b9da-2699-4225-b102-9febad31a8b8" />

- 5-Way Navigation Switch
- Time of Flight Sensor VL 53L0X x2 
- Color Sensor x2 - https://www.waveshare.com/catalog/product/view/id/3660/s/tcs34725-color-sensor/category/37/?utm
- Potentiometer
- Speaker
- PushButtons
- SparkFun Simultaneous RFID Reader M6E Nano - https://www.sparkfun.com/sparkfun-simultaneous-rfid-reader-m6e-nano.html
- RFID Tags x6 - https://www.digikey.com/en/products/detail/parallax-inc/28141/1774533

### 3D Print Files

- [Mouse Droid Chassis Extension](https://www.thingiverse.com/thing:4899855)
- [Mouse Droid](https://www.thingiverse.com/thing:1210667)

## References

- https://learn.sparkfun.com/tutorials/simultaneous-rfid-tag-reader-hookup-guide/all
- https://www.mazes.ws/mazes-simple-puzzle-five.htm
