# CAD

3D-printable parts for the robot's body, as STL files in millimetres. Click any file on GitHub to turn it around in the 3D viewer.

The robot is built in layers. The four N20 motors clamp to the underside of the base plate with the motor mounts, and the battery sits between them. The middle plate goes on top of the base plate, and the canopy covers it. The couplers connect each motor shaft to its wheel.

## Parts

<table>
  <tr><th>File</th><th>Print</th><th>Size (mm)</th><th>What it is</th></tr>
  <tr>
    <td><a href="BasePlate.stl">BasePlate.stl</a></td>
    <td>1</td>
    <td>120 × 62 × 10</td>
    <td>The bottom plate. The motors mount underneath it. It has 2.1 mm holes for the M2 screws that hold the motor mounts, and 3.1 mm holes for M3.</td>
  </tr>
  <tr>
    <td><a href="Middle%20Plate.stl">Middle Plate.stl</a></td>
    <td>1</td>
    <td>120 × 62 × 24</td>
    <td>The second layer, on top of the base plate, with posts and long cut-outs.</td>
  </tr>
  <tr>
    <td><a href="Canopy.stl">Canopy.stl</a></td>
    <td>1</td>
    <td>99 × 60 × 22</td>
    <td>The cover on top. Four 3.1 mm holes (M3) to fix it down.</td>
  </tr>
  <tr>
    <td><a href="Motor%20mount.stl">Motor mount.stl</a></td>
    <td>4</td>
    <td>22 × 14 × 10</td>
    <td>A strap that clamps one N20 gearbox to the base plate, with two M2 holes in each tab.</td>
  </tr>
  <tr>
    <td><a href="Coupler.stl">Coupler.stl</a></td>
    <td>4</td>
    <td>15.7 long, 6.5 hex</td>
    <td>Shaft-to-wheel coupler: a hex body about 6.5 mm across flats with a round spigot at one end and a tighter bore (about 2.8 mm).</td>
  </tr>
  <tr>
    <td>N20 Hexagonal Coupler with Grub Screw <a href="N20%20Hexagonal%20Coupler%20with%20Grub%20Screw%20v1.stl">v1</a>, <a href="N20%20Hexagonal%20Coupler%20with%20Grub%20Screw%20v2.stl">v2</a>, <a href="N20%20Hexagonal%20Coupler%20with%20Grub%20Screw%20v3.stl">v3</a>, <a href="N20%20Hexagonal%20Coupler%20with%20Grub%20Screw%20v4.stl">v4</a></td>
    <td>4</td>
    <td>15 long, 6.5–6.6 hex</td>
    <td>Couplers held on the N20's 3 mm shaft by a grub screw from the side. v1 holds two early shapes side by side, one with a round collar and one plain hex. v2 is a plain hex. v3 and v4 add a boss that makes the grub screw hole longer.</td>
  </tr>
</table>

The coupler version V4 worked the best for my motors and my wheels. It may differ for you.

## Printing

<ul>
  <li>Print the plates in high infill and the canopy in low infill. I used PLA for printing these.</li>
  <li>The couplers should be printed in the highest possible infill and use M4 Grub screws to tighten around the shaft's flat face. I used PETG for printing these, although PLA should work too.</li>
</ul>

## Hardware for assembly

<ul>
  <li>M2 screws for the motor mounts (four per mount)</li>
  <li>M3 screws for the plates and canopy</li>
  <li>M4 Grub screws for the couplers</li>
  <li>4 × N20 gear motors with encoders and 4 mecanum wheels</li>
</ul>

Screw lengths and the grub screw size aren't recorded anywhere in the repository, so measure them against your printed parts.
