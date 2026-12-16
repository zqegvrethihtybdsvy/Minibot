# Operator-stepped minibot mission

Run from the extracted project on the Pi. Keep the existing Pi hardware dependencies and camera calibration. The Express driver is PyRPlidar (Python package `pyrplidar`), in addition to the existing `rplidar` import in the team's EKF. Pillow provides map rendering and GIF export. To install the additional packages in the Python environment used for the mission, run `python3 -m pip install pyrplidar Pillow`.

```bash
python3 master.py --camera-display --record --show-coordinates
```

Press Enter or type `next` at each numbered prompt. Type `q` at a prompt to quit. Ctrl+C requests shutdown while an action is running. The motion worker checks odometry and LiDAR throughout movement. The main process waits for a completed action before displaying the next prompt.

| Step | Action |
|---|---|
| 1–4 | I2C on, I2C off, UART on, UART off. Each command has its own prompt. |
| 5 | Localize from the fixed beacons. View the live map at http://10.3.141.1:8050/. |
| 6 | Close the map. LiDAR localization continues. |
| 7 | Drive to (770, 550) mm and turn to +Y to view the stack at (770, 950) mm. |
| 8 | Open the camera. With `--camera-display`, view its annotated stream at http://10.3.141.1:8050/. |
| 9 | Detect upright ID 13 box faces, lock the lowest visible tag in a single column and align. The bottom tag must be visible when first acquiring the stack. |
| 10 | Approach in measured increments. Turn on I2C at the first measured gap at or below 50 mm. Turn on UART after verifying a 10 ± 1 mm gap at rest. |
| 11 | Turn off both LEDs, stop the camera stream, and close the camera. |
| 12 | Back clear of the stack and navigate to (2000, 0) mm. |
| 13 | Face −X and reverse toward the X = 3000 mm wall. Reduce speed near the edge. Stop on both debounced switches, with travel, time, corridor and single-contact limits. |
| 14 | End acquisition, release hardware and finish the recording if enabled. |

The default camera model assumes a level, centred mount. Use the existing camera pitch, yaw, roll and offset options for your actual installation. The mission tests each tag's face normal in the chassis frame to reject ground tags, including ground tags printed with ID 13. It uses a 70 mm black square and a 100 mm lens-to-bumper setback. The default 10 mm target refers to the front centre of the bumper. Set `--bumper-half-width-mm` to include the nearer bumper corner.

## Camera preview

Both the mission and the standalone camera tool default to preview off. Use one camera owner at a time. In the mission, `--camera-port 8000` changes the step 8 preview to port 8000. Without the override, the mission reuses the map's port 8050 after step 6.

For the supplied camera tracker by itself, run:
```bash
python3 camera/multi_marker_camera.py --camera-display
```
Its standalone preview is at http://10.3.141.1:8000/. The mission imports this same module.

## LiDAR and recording

The worker queries the device's advertised scan periods and packet types, selects a nominal 8 kHz Express mode, sets motor PWM to 800, and logs measured samples/s every five seconds. The scanner must advertise a compatible mode. Sampling frequency counts laser points per second; a revolution contains many points.

Recording and beacon coordinate labels are off by default. With `--record`, LiDAR acquisition starts during startup so the recording spans the LED demonstrations and the motion steps. Without recording, acquisition starts at step 5. The map shows the robot's X/Y and heading, measured points and detected beacon candidates. Add `--show-coordinates` for beacon X/Y labels.

Each recorded run gets a unique directory beneath `runs/` in the launch directory. Use `--output-dir PATH` to choose another location. The JSON includes every received raw sample (quality, raw angle in degrees, range in mm), timestamps relative to LiDAR worker startup, measured sample rate, table-frame points, robot poses and beacon detections. Raw samples with no valid return stay in the log. Scans before the first global pose are in `prelock`; localized scans are in `frames` with the team's replay keys. X and Y are mm, and pose heading is radians. The GIF samples the timeline at up to four frames per second to limit Pi memory use. Full-rate data stays in JSON.

Step 14 produces `run.json` and `run.gif`. A controlled early exit closes the JSON if acquisition has started. To export or regenerate its GIF:

```bash
python3 replay.py runs/YOUR_RUN/run.json --show-coordinates
```

The program prints the actual recording directory when it starts. An abrupt power loss can leave a `.partial` file.
