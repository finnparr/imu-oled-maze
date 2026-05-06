# IMU OLED Maze

A handheld IMU-controlled rolling ball maze built with an Arduino Nano 33 BLE Rev2, Arduino Uno R3, TCA9548A I2C multiplexer, and six SSD1306 OLED displays.

The device uses physical tilt input to control a ball through a maze displayed across six small OLED screens. The Nano handles IMU sensing, game physics, wall collision, timing, and reset behavior. The Uno handles display rendering through the I2C multiplexer.

## Project Overview

This project began as a handheld orientation-controlled display concept. The original goal was to create a small device that could act like a simple AR/VR-style portal, where the user could rotate the device and look around stored visual content.

The final version became a six-OLED rolling ball maze. This pivot kept the main idea of motion-controlled display interaction, but made the project more achievable with the available hardware. Instead of rotating the device to look around a 360-degree image, the user tilts the device to move a ball through a maze.

The final system demonstrates:

- Real-time IMU-based control
- Serial communication between two Arduino boards
- I2C display multiplexing
- Six-screen OLED rendering
- Maze wall collision
- Finish detection
- Run timer and best-time tracking
- Shake-to-reset behavior

## Final Hardware

Main components:

- Arduino Nano 33 BLE Rev2
- Arduino Uno R3
- TCA9548A I2C multiplexer
- Six SSD1306 OLED displays, 128 x 64 pixels each
- External 5V power module for OLEDs and multiplexer
- Breadboard and jumper wiring
- Common ground shared between all boards and power supplies

## System Architecture

The final project uses a distributed architecture:

```text
User tilt
   ↓
Arduino Nano 33 BLE Rev2
- onboard IMU
- neutral calibration
- ball physics
- wall collision
- timer / best time
- shake reset
   ↓ Serial UART
Arduino Uno R3
- receives game messages
- parses ball/state data
- renders maze and game screens
   ↓ I2C
TCA9548A I2C Multiplexer
   ↓
Six SSD1306 OLED Displays
```

The Nano sends compact serial messages to the Uno. The Uno then updates the OLED displays through the TCA9548A multiplexer.

## Display Layout

The six OLEDs are arranged as a 3 x 2 grid:

```text
[ CH3 ][ CH4 ][ CH5 ]
[ CH0 ][ CH1 ][ CH2 ]
```

Each OLED is 128 x 64 pixels, so the full virtual maze display is:

```text
384 x 128 pixels
```

The top row is physically upside down relative to the bottom row, so screen rotation is handled in software.

## Serial Protocol

The final version uses an event-based serial protocol.

During gameplay, the Nano sends only the ball position:

```text
B,x,y
```

Example:

```text
B,143,82
```

When the player wins, the Nano sends:

```text
W,elapsedMs,bestMs
```

When the game is recalibrating after a shake reset, the Nano sends:

```text
C
```

After calibration finishes and a new run starts, the Nano sends:

```text
R
```

This keeps normal gameplay messages short and avoids unnecessary full-screen redraws on the Uno.

## Repository Structure

```text
imu-oled-maze/
├── final/
│   ├── nano_final/
│   │   └── nano_final.ino
│   └── uno_final/
│       └── uno_final.ino
│
├── milestones/
│   ├── milestone1_static_maze/
│   ├── milestone3_fake_ball_serial/
│   ├── milestone4_imu_physics_no_collision/
│   ├── milestone5_wall_collision/
│   └── milestone6_polish/
│
├── debug_tests/
    ├── i2c_scanner/
    ├── tca_oled_tests/
    ├── imu_tests/
    ├── serial_tests/
    └── display_tests/

```

## Final Code

The final working game code is stored in the `final/` folder.

Use:

```text
final/nano_final/
```

for the Nano 33 BLE Rev2 sketch.

Use:

```text
final/uno_final/
```

for the Uno R3 sketch.

The Nano sketch handles:

- IMU reading
- Neutral calibration
- Ball physics
- Wall collision
- Finish detection
- Timer and best time
- Shake reset
- Serial messages to Uno

The Uno sketch handles:

- Serial receive and parsing
- TCA9548A channel selection
- OLED rendering
- Maze drawing
- Ball drawing
- Win screen
- Calibration screen

## Milestones

The project was built in stages.

### Milestone 1: Static Maze Renderer

The Uno draws a continuous maze across all six OLED screens. This milestone proved that the display mapping, screen rotation, and wall rendering worked.

### Milestone 3: Fake Ball Serial Test

The Nano sends fake ball coordinates to the Uno. The Uno receives the coordinates and draws the ball on the maze. This proved the serial connection and multi-screen ball rendering before IMU physics was added.

### Milestone 4: IMU Physics Without Collision

The Nano reads the IMU and moves the ball based on device tilt. The ball is not constrained by internal maze walls yet. This milestone was used to tune sensitivity, friction, and maximum velocity.

### Milestone 5: Wall Collision

The Nano uses the same maze wall list as the Uno to prevent the ball from passing through walls. This turned the project from a motion demo into a playable maze game.

### Milestone 6: Polish

The final polish added:

- Win state
- Timer
- Best-time tracking
- Shake reset
- Hold-still calibration screen
- Event-based serial messages
- Revised maze map

## Debug Tests

The `debug_tests/` folder contains sketches used during development to isolate hardware and communication issues.

These include:

- I2C scanner tests
- TCA9548A channel tests
- OLED display tests
- Nano IMU tests
- Nano-to-Uno serial tests

These files are included to show the debugging process and development progression.

## Key Technical Challenges

### Nano I2C Reliability

The original plan was for the Nano to control both the IMU and the displays. During testing, the Nano I2C setup was unreliable with the OLEDs and TCA multiplexer. The final design uses the Nano for sensing and game logic, and the Uno as a dedicated display controller.

### TCA9548A Header Contact

The TCA multiplexer initially produced inconsistent results because the header pins were not soldered. Some channels worked only intermittently. Applying stronger mechanical pressure to the pins made the connection stable enough for the prototype.

### Display Latency

The OLEDs use full-buffer SSD1306 updates over I2C. Updating all six screens every frame was too slow. The final code redraws only the screen or screens affected by the ball during normal gameplay.

### Screen Gaps

The six OLEDs are physically separated, so screen transitions are not perfectly seamless. The maze design avoids placing the most important narrow passages directly at screen gaps.

## Final Performance

The completed game is playable. The user tilts the device to move the ball through the maze, collides with walls, reaches the finish, sees the run time, and can shake the device to reset for another run.

The main remaining limitation is display latency when crossing between screens. This is caused by the need to update multiple SSD1306 OLEDs over I2C.

## Future Improvements

Possible improvements include:

- Soldering the TCA header pins for a more permanent build
- Shortening and securing wiring
- Improving the physical enclosure
- Using a single larger display instead of six OLEDs
- Using faster displays or a faster display interface
- Implementing partial display updates
- Adding more levels or difficulty settings
- Storing best time in nonvolatile memory

## Libraries Used

The project uses standard Arduino libraries and display libraries, including:

- `Wire.h`
- `SoftwareSerial.h`
- `Adafruit_GFX.h`
- `Adafruit_SSD1306.h`
- `Arduino_BMI270_BMM150.h`

## Author

Finn Parr  
CMPE 3815: Microcontroller Systems  
University of Vermont
