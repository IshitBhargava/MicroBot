# Test firmwares

Small standalone sketches. Some check that one part of the robot works on its own, the others help with calibration. Flash one in place of the robot firmware, use it, then flash the robot firmware back. All of them use the same pins and I2C wiring as the robot and talk at 115200 baud.

<table>
  <tr><th>Sketch</th><th>What it's for</th></tr>
  <tr>
    <td>Bootsel_test</td>
    <td>Checks that the BOOTSEL button can be read from the sketch. The LED follows the button and the serial monitor prints each press and release.</td>
  </tr>
  <tr>
    <td>pico2_tof4</td>
    <td>The four VL53L0X sensors behind the TCA9548A, on their own. Prints <code>loop_rate,dist1,dist2,dist3,dist4</code> as CSV, distances in mm, -1 for no valid reading. dist1 to dist4 are channels 7, 6, 5 and 4.</td>
  </tr>
  <tr>
    <td>GY87_Sensor_test</td>
    <td>The GY-87 on its own: MPU6050, QMC5883P and BMP180 with the same attitude filter as the robot. Prints roll, pitch, compass heading, acceleration, altitude and temperature. <code>c</code> runs the compass calibration, <code>z</code> zeroes the altitude.</td>
  </tr>
  <tr>
    <td>Compass_Mapping</td>
    <td>Works out which way the compass chip's axes point relative to the robot. Keep it still for the first few seconds after power-up, then send <code>s</code> and turn the board through every orientation for 25 s. It tries all 24 possible axis mappings and ranks them by how steady the field comes out; the right mapping gives a constant field. It prints the best <code>magToBody()</code> line, or says your current one is already right, plus a compass calibration from the same data. <code>x</code> aborts.</td>
  </tr>
  <tr>
    <td>IMU_Calibration</td>
    <td>Temperature calibration of the gyro, accelerometer and compass. The robot sits completely still for 30 to 60 minutes while it warms up from cold, and the sketch fits how each reading drifts with the chip temperature. <code>f</code> prints the lines to paste into the robot firmware. Full instructions are at the top of the file.</td>
  </tr>
  <tr>
    <td>motor_consistency_tester</td>
    <td>Runs all four motors open loop at the same duty for the same time and compares their encoder counts. <code>test</code> uses duty 150 for 3 s, <code>test 120</code> sets the duty, <code>test 120,2000</code> also sets the time in ms, and a negative duty runs them counter-clockwise. Shows each motor against the average and prints a CSV line.</td>
  </tr>
</table>

## Notes

<ul>
  <li>The motors are switched off in IMU_Calibration, so the robot can't creep during the long run and no motor current disturbs the compass.</li>
  <li>For Compass_Mapping and the compass calibration, turn the robot through tilts and flips as well as flat spins, and keep away from steel, laptops and phones.</li>
</ul>
