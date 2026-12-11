# Configurator

PC-side tools for setting up and testing the robot. ControlApp is the main one: it connects to the robot over USB serial and has tabs for everything from live telemetry to calibration. There is also a lightweight serial plotter and an offline maze simulator.

<table>
  <tr><th>File</th><th>What it is</th></tr>
  <tr><td><code>ControlApp.py</code></td><td>Ground control app for the robot</td></tr>
  <tr><td><code>Plotter.py</code></td><td>Simple serial plotter for any <code>name:value</code> stream</td></tr>
  <tr><td><code>Maze_sim/simulator.py</code></td><td>Flood-fill simulator that runs on a picture of a maze</td></tr>
</table>

## ControlApp

```
pip install pyqt5 pyqtgraph pyserial numpy
python ControlApp.py
```

Pick the port and press Connect. The app asks the robot for its map and goal and takes the maze size from it, so there is nothing to configure on the PC side. Auto-reconnect is on by default, so the port reopens by itself when the robot resets. "log file" writes every serial line to a <code>logs/</code> folder next to the app.

<ul>
  <li><b>Dashboard</b>: a drawing of the robot with live wheel setpoints and rpm and the four wall distances, a heading dial with roll and pitch, run status, and the wheel slip being learned.</li>
  <li><b>Graphs</b>: plot any telemetry value. Presets for wheels, heading, odometry and slip, plus freeze and fit buttons.</li>
  <li><b>Odometry</b>: the path the wheels think they drove, drawn over the cell grid.</li>
  <li><b>Maze</b>: the live map, or the one saved in flash. Double-click a cell to make it the goal, and move single cells from here.</li>
  <li><b>Drive</b>: drive with the keyboard or the on-screen pad, heading hold, or set wheel rpm directly.</li>
  <li><b>Tuning</b>: move profile, wheel slip, heading loop gains, cell pitch and solver settings, with Read and Send buttons to sync them with the robot.</li>
  <li><b>Calibration</b>: IMU calibrations, ToF calibration (<code>tcal</code>, <code>ccal</code>), standstill readings, and a box that collects every line the robot prints for pasting back into the firmware.</li>
</ul>

At the bottom there's a console with filters and a command line with history and completion.

<table>
  <tr><th>Key</th><th>Action</th></tr>
  <tr><td><kbd>Esc</kbd></td><td>E-stop</td></tr>
  <tr><td><kbd>Ctrl</kbd>+<kbd>D</kbd></td><td>Dark / light theme</td></tr>
  <tr><td><kbd>F5</kbd></td><td>Ask the robot for its map</td></tr>
  <tr><td><kbd>Ctrl</kbd>+<kbd>L</kbd></td><td>Jump to the command line</td></tr>
  <tr><td><kbd>F1</kbd></td><td>List of robot commands</td></tr>
  <tr><td><kbd>Ctrl</kbd>+<kbd>S</kbd></td><td>Save telemetry as CSV</td></tr>
</table>

The docstring at the top of the file still calls it <code>maze_gcs.py</code>. That was its earlier name; the file is the same app.

## Plotter

```
pip install pyqt5 matplotlib pyserial
python Plotter.py
```

Reads lines like `title:val,title:val,...` from a serial port and plots every value it finds over time. Tick the channels you want in the list on the left (All / None for quick selection). The Window box limits the plot to the last few seconds (0 shows everything), and there are Pause and Clear buttons. If you tick `px` or `py`, it switches to drawing py against px as a path.

It works with any of the firmwares here, but ControlApp is the better choice for the robot itself.

## Maze simulator

```
pip install numpy pillow
cd Maze_sim
python simulator.py maze1.png --start bl
```

Takes a PNG of a maze (white background, black wall lines, square cells) and simulates the robot solving it in a single run with no map. The robot only learns walls the way the real one does: four ToF rays from the cell centre, north, east, south and west, up to `--range` metres. It plans with optimistic flood fill, treating unknown walls as open and re-planning after every new wall.

It saves two images in `sim_out/`: `<maze>_route.png` with the full route driven, dead ends included, and `<maze>_net.png` with the loops taken out. It also prints the number of moves, straight runs, a time estimate, and the best possible route for comparison.

<table>
  <tr><th>Option</th><th>Default</th><th>Meaning</th></tr>
  <tr><td><code>--cells</code></td><td>auto</td><td>Cells per side, if auto-detection gets it wrong</td></tr>
  <tr><td><code>--start</code></td><td><code>bl</code></td><td>Start corner (<code>tl</code>, <code>tr</code>, <code>bl</code>, <code>br</code>); the goal is the opposite corner</td></tr>
  <tr><td><code>--cell-size</code></td><td>0.22</td><td>Cell pitch in metres. The current maze is 0.24.</td></tr>
  <tr><td><code>--range</code></td><td>1.0</td><td>How far the ToF sensors can be trusted, in metres</td></tr>
  <tr><td><code>--vmax</code>, <code>--accel</code></td><td>0.8, 2.0</td><td>Speed (m/s) and acceleration (m/s²) for the time estimate</td></tr>
  <tr><td><code>--gif</code></td><td>off</td><td>Also save an animation of the run</td></tr>
  <tr><td><code>--demo</code></td><td>off</td><td>Generate a random maze instead of loading one (<code>--demo-size</code>, <code>--seed</code>)</td></tr>
</table>

`maze1.png` to `maze3.png` are example mazes, and `sim_out/` has the results for them.
