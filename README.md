# MicroBot

A small mecanum-wheel robot that solves a maze on its own. It can also be driven by hand with an RC transmitter.

It runs on a Raspberry Pi Pico 2. Four time-of-flight sensors, one on each side, find the walls, and an IMU keeps the heading. The robot never turns around. It strafes left and right and drives forward and back, so "north" in the maze is simply the way it was facing when it started. It plans with flood fill and falls back to wall following if it loses track of where it is.

<table>
  <tr>
    <td><img src="Images/Front.jpg" width="260" alt="Front"></td>
    <td><img src="Images/Top.jpg" width="260" alt="Top"></td>
    <td><img src="Images/Right.jpg" width="260" alt="Right side"></td>
  </tr>
  <tr>
    <td><img src="Images/Back.jpg" width="260" alt="Back"></td>
    <td><img src="Images/Bottom.jpg" width="260" alt="Bottom"></td>
    <td><img src="Images/Battery.jpg" width="260" alt="Battery"></td>
  </tr>
</table>

## What's in this repository

<table>
  <tr><th>Folder</th><th>Contents</th></tr>
  <tr>
    <td><a href="Autonomous%20Firmwares/">Autonomous Firmwares</a></td>
    <td>The maze-solving firmware, from the first heading-hold test to the current version. Use folder 13.</td>
  </tr>
  <tr>
    <td><a href="Manual%20firmwares/">Manual firmwares</a></td>
    <td>Firmware for driving the robot with the RC transmitter, v1 to v5.</td>
  </tr>
  <tr>
    <td><a href="Test%20firmwares/">Test firmwares</a></td>
    <td>Small standalone sketches for checking each part and calibrating the sensors.</td>
  </tr>
  <tr>
    <td><a href="Configurator/">Configurator</a></td>
    <td>PC tools: the control app, a serial plotter and a maze simulator.</td>
  </tr>
  <tr>
    <td><a href="Images/">Images</a></td>
    <td>Photos of the robot.</td>
  </tr>
  <tr>
    <td><a href="Microbot/">CAD</a></td>
    <td>Files for 3D printing the chassis</td>
  </tr>
</table>

## Hardware

<ul>
  <li>Raspberry Pi Pico 2 (RP2350). The firmware only uses things the RP2040 Pico has too.</li>
  <li>4 N20 gear motors with quadrature encoders (814 counts per wheel turn after x4 decoding) and mecanum wheels, 30 mm radius</li>
  <li>Motor drivers with two direction inputs and one PWM enable per motor (TB6612FNG)</li>
  <li>4 × VL53L0X time-of-flight sensors behind a TCA9548A I2C multiplexer: front, back, left, right</li>
  <li>GY-87 board: MPU6050 gyro and accelerometer, QMC5883P compass, BMP180 barometer</li>
  <li>Flysky R6B receiver in PWM mode, 4 channels (only needed for RC driving) along with level shifter</li>
  <li>2S 7.4 V 850 mAh LiPo</li>
  <li>LM2596 Buck to get 6V for motors</li>
  <li>5V/3A buck for powering the electronics</li>
</ul>

### Wiring

<table>
  <tr><th>Motor</th><th>CW</th><th>CCW</th><th>EN (PWM)</th><th>Encoder A / B</th></tr>
  <tr><td>Front left</td><td>GP26</td><td>GP28</td><td>GP16</td><td>GP8 / GP9</td></tr>
  <tr><td>Front right</td><td>GP11</td><td>GP10</td><td>GP15</td><td>GP6 / GP7</td></tr>
  <tr><td>Back left</td><td>GP22</td><td>GP27</td><td>GP17</td><td>GP2 / GP3</td></tr>
  <tr><td>Back right</td><td>GP13</td><td>GP12</td><td>GP14</td><td>GP4 / GP5</td></tr>
</table>

<ul>
  <li>I2C0 on GP0 (SDA) and GP1 (SCL) at 400 kHz. TCA9548A at 0x70, MPU6050 at 0x68, QMC5883P at 0x2C (reached through the MPU's I2C bypass), BMP180 at 0x77.</li>
  <li>The ToF sensors sit on multiplexer channels 7, 6, 5 and 4: front, back, left, right.</li>
  <li>RC channels 1 to 4 go to GP18 to GP21. Channel 1 strafes, 2 drives forward and back, 4 rotates.</li>
</ul>

The GY-87 is mounted on its edge, so the axis mapping in the firmware (`imuToBody()` and `magToBody()`) matches this robot only. Mount it differently and those two functions need changing.

## Getting started

<ol>
  <li>Install the <a href="https://github.com/earlephilhower/arduino-pico">arduino-pico</a> board package in the Arduino IDE.</li>
  <li>Each firmware folder carries a copy of the Pololu VL53L0X library in <code>libraries/</code>. Copy it into your Arduino libraries folder, or install "VL53L0X by Pololu" from the Library Manager.</li>
  <li>Open <code>Autonomous Firmwares/13. Compass usage fixed v2/firmware/firmware.ino</code>, set the maze size, start and goal at the top, and upload.</li>
  <li>Calibrate the sensors. The steps are in the <a href="Autonomous%20Firmwares/">Autonomous Firmwares</a> README.</li>
  <li>Connect <a href="Configurator/">ControlApp.py</a> over USB to watch it run.</li>
</ol>

## License

MIT, see <a href="LICENSE">LICENSE</a>. The VL53L0X library copies inside the firmware folders are Pololu's and keep their own license file.
