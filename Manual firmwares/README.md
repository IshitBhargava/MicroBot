# Manual firmwares

Firmware for driving the robot by hand. The goal of this folder was to make the robot move reliably with an RC transmitter, using a Flysky R6B receiver in PWM mode with 4 channels. The autonomous firmware grew out of v5.

Each folder is a complete Arduino sketch, `firmware/firmware.ino`, with a copy of the Pololu VL53L0X library in `libraries/`.

## Versions

<table>
  <tr><th>Version</th><th>What it adds</th></tr>
  <tr>
    <td>MicroBot v1</td>
    <td>Closed-loop speed control on all four wheels. Encoders are read with GPIO interrupts, a PID per wheel runs on core 1, and the RC sticks are mixed into mecanum wheel speeds.</td>
  </tr>
  <tr>
    <td>MicroBot v2</td>
    <td>Encoders moved to the PIO, one state machine per wheel, so counting happens in hardware and no edges are missed. Higher PID gains.</td>
  </tr>
  <tr>
    <td>MicroBot v3</td>
    <td>Adds the sensors: GY-87 attitude (roll, pitch, compass heading, barometer altitude) and the four ToF distances, read between PID ticks on core 1. Compass calibration (<code>c</code>) and barometer zero (<code>z</code>).</td>
  </tr>
  <tr>
    <td>MicroBot v4</td>
    <td>Six-position accelerometer calibration (<code>a</code>, <code>n</code>) and level trim (<code>l</code>).</td>
  </tr>
  <tr>
    <td>MicroBot v5</td>
    <td>A velocity layer: the sticks now ask for a body speed (up to 1.2 m/s sideways and forward) and a rotation rate, and the rotation is closed on the gyro, so the robot drives straight even if one wheel slips. Speeds measured from the encoders, and a <code>vel</code> serial command.</td>
  </tr>
</table>

## RC setup

<ul>
  <li>Receiver channels 1 to 4 go to GP18 to GP21.</li>
  <li>Channel 1 strafes (stick right = right), channel 2 drives forward and back, channel 4 rotates (stick right = clockwise). Channel 3 isn't used.</li>
  <li>Pulse range is 995 to 1970 µs with the centre at 1485 µs and ±5 µs of deadband. Pulses outside 800 to 2200 µs are ignored, and after 100 ms without a valid pulse the channel reads as zero, so the robot stops if the receiver loses signal.</li>
  <li>If a channel moves the robot the wrong way, flip its <code>SIGN_STRAFE</code>, <code>SIGN_FWD</code> or <code>SIGN_ROT</code> to <code>-1.0f</code>.</li>
</ul>

## Serial commands

115200 baud. Telemetry is printed as `key:value` lines.

<table>
  <tr><th>Command</th><th>From</th><th>What it does</th></tr>
  <tr><td><code>rpm 100,200,300,400</code></td><td>v1</td><td>Set each wheel's rpm directly (FL, FR, BL, BR). RC control is switched off.</td></tr>
  <tr><td><code>rc</code></td><td>v1</td><td>Back to RC control</td></tr>
  <tr><td><code>c</code></td><td>v3</td><td>Start or stop the compass calibration (rotate the robot in every direction)</td></tr>
  <tr><td><code>z</code></td><td>v3</td><td>Re-zero the barometer altitude</td></tr>
  <tr><td><code>a</code>, <code>n</code></td><td>v4</td><td>Six-position accelerometer calibration, capture a position</td></tr>
  <tr><td><code>l</code></td><td>v4</td><td>Level trim, with the robot on a flat surface</td></tr>
  <tr><td><code>vel 0.2,0,0</code></td><td>v5</td><td>Drive at a body speed: strafe and forward in m/s, rotation in deg/s</td></tr>
</table>

## Before flashing

<ul>
  <li>Check <code>WHEEL_DIR</code> and <code>ENC_DIR</code>. Send <code>rpm 100,100,100,100</code> with the wheels off the ground: each wheel should turn clockwise and report positive rpm.</li>
  <li><code>COUNTS_PER_REV</code> is 672 in these versions. The autonomous firmware uses a measured 814 for the current motors, so check it against yours.</li>
  <li>The PID gains are starting values. Tune them for your motors and battery.</li>
</ul>
