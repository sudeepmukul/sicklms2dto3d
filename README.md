# LMS111 • Open3D mapper

![Synthetic height sweep rendered in Open3D](preview.png)

The preview and demo.ply show a simulated room with a cabinet. The gap behind the cabinet is unobserved space. All coordinates are metres. No inferred floors, ceilings or artificial layer spacing.

## Windows laptop • Python 3.11 or 3.12 x64

Extract and open PowerShell in the directory containing mapper.py.

    py -3.11 -m venv .venv
    .\.venv\Scripts\python.exe -m pip install -r requirements.txt
    .\.venv\Scripts\python.exe mapper.py --demo

Use -3.12 if appropriate. Below, replace python with .\.venv\Scripts\python.exe if using this environment. On Linux use python3 -m venv .venv and source .venv/bin/activate first. A graphical desktop and working OpenGL are required for interactive use.

## Ethernet

Use the scanner's configured IP and port. These IPs are examples. Check that your computer and scanner have distinct addresses on the same subnet. Close any program occupying the sensor connection. Choose one protocol configured on your device.

    python mapper.py --host 192.168.0.1 --port 2111 --output horizontal.ply
    python mapper.py --host 192.168.0.1 --binary --port 2112 --output horizontal.ply

The program polls sRN LMDscandata over TCP. It does not change persistent settings. The port alone does not switch protocol. A timeout can indicate incorrect CoLa mode, IP, port or a scanner that has not started measuring. Check the console. Only DIST1 is used. Valid range defaults to 0.5–20 m. Override with --range MIN MAX if necessary.

Drag to orbit, scroll to zoom, F to refit, S to save, Q to exit. On completion or exit, the output PLY is written automatically. Use a fresh --output filename for each session to avoid overwriting earlier results. In live mode, each valid scan replaces the previous one at the same pose. An empty scan leaves the previous display visible.

## Measure a 3D cloud

    python mapper.py --host 192.168.0.1 --manual --record session.hex --output lab.ply

Keep the scanner fixed in X, Y and heading. Use a rigid vertical slide or a measured tilt mount. Wait for motion to stop before entering each pair in the terminal. Enter q in the terminal to end acquisition and keep the viewer open. Each input triggers a new request. Use a new log name each run.

* Vertical slide example. At 0.80 m above your reference, enter **0 0.80**. Raise the level scanner by 5 cm, then enter **0 0.85**. Repeat at measured heights. More positions give denser coverage.
* Tilt example. With a pivot at 1.20 m, enter **-5 1.20**, **0 1.20**, **5 1.20** at the corresponding physical settings. Positive tilt raises the forward beam. Use decimal degrees and metres. Verify against a known wall before a large sweep.
* Sensor coordinates use X forward, Y left, Z up. The default forward beam is telegram angle 90 degrees. For scans already centred at zero use --forward 0. A known target directly ahead should appear on +X. The tilt axis is parallel to Y. --arm X Y Z specifies the vector in metres from pivot to optical origin at zero tilt. Default zero assumes they coincide. Height refers to the pivot with an arm configured. The transform is R_y(-tilt) applied to the beam plus arm, followed by height translation.
* Reuse --arm, --forward and --range during replay. The log stores only tilt, height and framed packet. One layer is retained per distinct pose, so memory grows with unique poses. This is stationary reconstruction. Moving horizontally, yawing, or continuous sweeps require additional pose tracking and synchronization. No SLAM or motor control is included.

## Existing HEX and Raspberry Pi

    python mapper.py --replay sample.hex --output slice.ply
    python mapper.py --replay session.hex --output rebuilt.ply

UTF-8 text, one full scan per line. Supported inputs are ASCII sRA/sSN LMDscandata with hexadecimal fields or framed CoLa A/B bytes as hex (spaces optional). Prefix each line with measured tilt|height| to combine layers, for example 0|1.25| followed by the full telegram. Untagged rows use --tilt and --height, both default zero. Bare distance lists, packet capture headers and incomplete fragments require conversion. sample.hex is synthetic.

On a Pi with NumPy installed, run without a desktop or Open3D. Use the IP reachable from the Pi.

    python3 mapper.py --host 192.168.0.1 --headless --count 100 --record check.hex --output latest.ply
    python3 mapper.py --host 192.168.0.1 --headless --manual --record sweep.hex --output sweep.ply

Copy sweep.hex to the laptop and replay it with --replay sweep.hex. The first command records 100 scans at one pose and saves the latest valid slice. To collect one example telegram use --count 1. Raw logs can include sensor identifiers and room geometry. Keep them private.

## Checks

Run python -m unittest -v. The tests cover fragmented and joined frames, binary checksum rejection, distance decoding, mock socket requests and geometry. The demo should yield 38,411 points spanning 2.8 m vertically. Check a real reconstruction against known dimensions before relying on it.

References: SICK LMS1xx manual, LMDscandata
https://www.sick.com/media/docs/1/31/331/operating_instructions_lms1xx_2d_lidar_sensor_en_im0031331.pdf
and Open3D viewer
https://www.open3d.org/docs/0.19.0/python_api/open3d.visualization.VisualizerWithKeyCallback.html
