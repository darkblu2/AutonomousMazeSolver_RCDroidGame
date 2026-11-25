# StarWarsRCDroid_EscapeTheShip
This is our final project for ECE4180 Embedded Systems Design.

### Project Description

Our project is a Star-Wars themed Maze game for people to play. A player plays as a RC Mouse Droid that attempts to escape the ship (get to the exit) while collecting Gems (detected by RFID tags), encountering different terrain (e.g. Icy floors/Burning floors) which would cause them to speed up (skid for a period of time/distance) or down, bumping into walls will incur a penalty to their score. 

The user can play this game via a Nav switch or the website, where they can send commands with direction and time e.g. `F2` to move forward for 2 seconds. They can also see stats of the game play and ending scores. Additionally, an LCD screen will display a win, loss, exit code and scores of the player and a Speaker will play sounds based on a win or a loss. The volume of the Speaker can be turned up or down by a Potentiometer. 

Finally, there is also an Autonomous mode of this game mimicking a “cheat code” where we will use the Flood Fill algorithm to find the shortest path to the exit. Flood fill path will be the shortest path that collects all gems and exits the maze, and considers the terrain difference effects as well. This will be our comparison for how we grade our players score time-wise. So if we take 3 minutes in Autonomous Mode to complete the path to the exit, and our player in Controller Mode takes 3 minutes 5 seconds this will give them a high score since they are relatively close to the shortest found path. The high scores and shortest path found will be saved in Non-Volatile Memory. 

![Maze Image](Images/finalproject_rcdroid_maze_formatted.png)

<img src="Images/finalproject_rcdroid_maze_formatted.png" alt="Screenshot" width="250" height="250">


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
