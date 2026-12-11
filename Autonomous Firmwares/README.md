# Autonomous firmwares

Firmware that makes the robot solve a maze by itself. The maze it was built for is 7 ft × 11 ft with a 24 cm cell pitch, which comes to 14 × 9 cells. Earlier versions targeted a 10 ft × 10 ft maze (13 × 13 cells).

It uses flood fill to plan and falls back to wall following when the position estimate is lost. Walls are found with the four ToF sensors only. The robot never rotates: every move is a strafe or a straight drive, and north is the way it faced when it started.

Each folder is a complete Arduino sketch, `firmware/firmware.ino`, with a copy of the Pololu VL53L0X library in `libraries/`. The comment block at the top of each `firmware.ino` is the full manual for that version.

## Which one to use

Folder 13, **Compass usage fixed v2**. The others are kept as history.

## Versions

<table>
  <tr><th>Folder</th><th>What it adds</th></tr>
  <tr>
    <td>1. Wall and yaw hold</td>
    <td>The base everything else builds on. Wheel speed PID and PIO encoders on core 1, a mecanum velocity layer, gyro yaw-rate loop and heading hold, side-sensor auto strafe that keeps the robot between the walls, the GY-87 attitude filter with compass, accelerometer and level calibration, and RC driving.</td>
  </tr>
  <tr>
    <td>2. Cell-mover v1</td>
    <td>Distance-controlled moves along one axis, <code>mv N 2</code> in cells or <code>mvm N 0.5</code> in metres. The cell pitch is learned from wall ends seen while driving.</td>
  </tr>
  <tr>
    <td>3. Cell-mover v2</td>
    <td>One-cell moves from a flick of the RC stick, referenced on the ToF sensors. BOOTSEL starts it. Side centring weights the nearer wall much more. <code>cen</code> stores the centred distances, and the cell pitch is set by hand.</td>
  </tr>
  <tr>
    <td>4. Cell-mover v3 with mapping</td>
    <td>Builds a 13 × 13 wall map while moving. Standstill readings (<code>win</code>), multi-cell moves (<code>go N 2</code>), ToF calibration (<code>ccal</code>, <code>tcal</code>) and a map printout.</td>
  </tr>
  <tr>
    <td>5. Solver v1</td>
    <td>The first full solver: flood fill to a goal cell (<code>solve</code>, <code>goal x y</code>). Tilt the robot to make it go limp and stop. Wheel slip is learned and kept in flash.</td>
  </tr>
  <tr>
    <td>6. Solver v2</td>
    <td>Maze settings moved into one block at the top (8 × 14 here). Before re-fixing, it checks the cell count against the map. A long-range look handles long corridors, and side openings passed while driving act as position marks. Wall following drives continuously along the wall. The cell pitch is fixed at 240 mm by default.</td>
  </tr>
  <tr>
    <td>7. Solver v3</td>
    <td>Re-fix after a doubtful move by driving to a wall the map knows. Wall following as a fallback, with hand-overs back to flood fill. A run clock that speeds things up when time runs short, and slip learned separately for each direction.</td>
  </tr>
  <tr>
    <td>8. Cell pitch learner</td>
    <td>Version 7 plus the cell pitch measured in the maze from opposite wall pairs (<code>pitch</code>).</td>
  </tr>
  <tr>
    <td>9. Tuned Mover</td>
    <td>Builds on 11. The maze orientation is picked with the first BOOTSEL press, by rolling or pitching the robot. Adds IMU temperature compensation (<code>itc</code>) with the measured coefficients filled in.</td>
  </tr>
  <tr>
    <td>10. Tuned mover</td>
    <td>Compass diagnostics (<code>mag</code>, <code>cy</code>, and <code>cyaw</code> in the telemetry). The compass gets its own slow heading loop (<code>cmp</code>) instead of going through the attitude filter, and the IMU calibrations can be run before the start.</td>
  </tr>
  <tr>
    <td>11. Map saver</td>
    <td>14 × 9 maze. The map is saved to flash after every run, and BOOTSEL chooses whether to load it (nose down) or start fresh. <code>smap</code> prints the saved map.</td>
  </tr>
  <tr>
    <td>12. Compass usage fixed v1</td>
    <td>The compass only corrects the heading while the wheels are stopped, because motor current throws it off while driving. The gyro's drift is measured at every stop and removed.</td>
  </tr>
  <tr>
    <td>13. Compass usage fixed v2</td>
    <td>Same as 12, with a stronger compass correction at the stops (<code>HDG_TAU</code> 2 s instead of 5 s).</td>
  </tr>
</table>

## Using version 13

### Settings

The block at the very top of `firmware.ino` holds the maze size (`MAZE_W`, `MAZE_H`), the start and goal cells, the cell pitch (`PITCH_FIXED_MM`, 240 mm) and the wall-following mode. Below it are the robot constants: `WHEEL_RADIUS_M`, `ROBOT_LX_M` and `ROBOT_LY_M` (half the axle and track distances), `COUNTS_PER_REV`, and the direction arrays `ENC_DIR` and `WHEEL_DIR`.

### Calibration

Most of these print a line or two of code to paste back into the sketch before flashing again. The IMU ones work before the start press, with the robot in your hand.

<ol>
  <li><code>COUNTS_PER_REV</code>: turn a wheel by hand a known number of times and count. 814 is the value for these motors.</li>
  <li>Directions: with the wheels off the ground, send <code>rpm 100,100,100,100</code>. Every wheel should turn clockwise and report positive rpm. If not, flip its entry in <code>WHEEL_DIR</code> or <code>ENC_DIR</code>.</li>
  <li>ToF: put the robot centred in a closed cell and send <code>ccal</code> to get <code>C_MM[]</code>. For per-sensor scale and offset use <code>tcal i mm</code> with a ruler, then <code>tcal i fit</code>.</li>
  <li>Accelerometer: <code>a</code>, then hold the robot still on each of its six faces and send <code>n</code> each time.</li>
  <li>Level: <code>l</code> on a flat floor.</li>
  <li>Compass: <code>c</code>, then slowly tumble the fully assembled robot through every orientation for 25 s, away from steel, laptops and phones. Check the result with <code>mag</code>.</li>
  <li>Temperature, optional: <a href="../Test%20firmwares/">IMU_Calibration</a> in Test firmwares.</li>
</ol>

Do the IMU steps after the robot has been on for a few minutes, so they match its running temperature.

### Running

Power it up and leave it still until the LED goes off (about 6 s; the gyro calibrates while the LED is on). Then use BOOTSEL. Each press counts when you let go, but the tilt is read when you press.

<table>
  <tr><th>Press</th><th>Hold the robot</th><th>Result</th></tr>
  <tr><td>1st</td><td>Rolled 30 to 45° to one side, or pitched nose up or down</td><td>Rolled: the maze is used as written in the settings (1 blink). Pitched: width and height are swapped (2 blinks).</td></tr>
  <tr><td>2nd</td><td>Nose down more than 20°, or level</td><td>Nose down loads the map saved by the last run. Level starts a fresh map.</td></tr>
  <tr><td>3rd</td><td>On the start cell, facing north, level</td><td>Starts solving.</td></tr>
</table>

Hold BOOTSEL for 1.5 s before the start to clear the choices. To stop, tilt the robot past 60° or send `stop`. After a run, the map is saved once the robot has stood still for a second; three quick blinks mean it's done and you can switch off.

### Heading

Roll and pitch come from a Madgwick filter. The heading is the gyro, corrected by the compass only while the wheels are stopped, and the gyro's drift is measured at every stop. Send `cmp` to see what the compass loop is doing. `cmp 5` makes it gentler, `m` switches the compass off, and `cmp drive 1` lets it work while driving too. These last until power-off. For a permanent change, edit `HDG_TAU` or `g_magUse`.

### Commands you'll use most

<table>
  <tr><td><code>solve</code>, <code>stop</code>, <code>reset</code></td><td>Start or stop solving, new start at the current position</td></tr>
  <tr><td><code>goal x y</code>, <code>go N 2</code></td><td>Set the goal, move cells by hand</td></tr>
  <tr><td><code>map</code>, <code>smap</code></td><td>Print the map in memory, or the one saved in flash</td></tr>
  <tr><td><code>win</code></td><td>One standstill reading: distances, walls, offsets</td></tr>
  <tr><td><code>ks</code>, <code>pitch</code></td><td>Wheel slip per direction, cell pitch</td></tr>
  <tr><td><code>mag</code>, <code>cy</code>, <code>cmp</code></td><td>Compass check and heading loop</td></tr>
  <tr><td><code>tel 0/1</code>, <code>mzdbg 0/1</code></td><td>Telemetry and drive debug output</td></tr>
</table>

Serial runs at 115200. Telemetry is one line of `key:value` pairs every 200 ms, which the <a href="../Configurator/">Configurator</a> app and the Arduino Serial Plotter can both read.

> [!NOTE]
> The Arduino Serial Plotter is limited to 8 channels only and therefore is not recommended.
