# CoDrone EDU MATLAB Toolkit

A set of MATLAB tools for flying the Robolink CoDrone EDU without Python. The serial protocol was reverse engineered from the official `codrone-edu` Python library (v2.8, connection steps checked against v2.11), then reimplemented as native MATLAB code. No toolboxes required beyond base MATLAB R2019b or later.

The toolkit has four files that work together:

- **CoDroneEDU.m** — the low level driver (serial comms, packet framing, CRC, sensor reads)
- **CoDroneApp.m** — a flight control GUI with keyboard input, live sensors, and data logging
- **CoDroneMission.m** — a mission planner with text commands, waypoint grid, patterns, and autopilot features
- **CoDroneDiagnose.m** — a connection check that reports why a controller or drone isn't answering

All four go in the same folder on your MATLAB path.


## Getting started

1. Plug the Smart Controller into your computer via USB. Make sure it shows "LINK" on its OLED screen.
2. Power on the drone and let it pair with the controller (solid LED means paired).
3. In MATLAB:

```matlab
CoDroneApp
```

   If CoDroneApp is already open, running it again brings that window to the front instead of opening a second copy.

4. The dropdown lists each serial port with what it is, and pre-selects the one marked "CoDrone controller". Click **Connect**. If you plugged the controller in after opening the app, click the refresh button first. A port marked "(in use)" is already open in another program; see Troubleshooting.
5. The status bar should read "Connected on COMx". If it shows an orange or red message instead, that message says which part didn't answer and what to do (see Troubleshooting).


## CoDroneEDU.m — the driver

This is the class that talks to the hardware. You can use it standalone without the GUIs:

```matlab
drone = CoDroneEDU();
drone.connect('COM5');      % or leave empty to auto detect
drone.takeoff();
pause(3);
drone.land();
drone.close();
```

### Connection

| Method | What it does |
|--------|-------------|
| `drone.connect()` | Find the controller by its USB vendor ID (0483), open it at 57600 baud, and check that the controller and drone answer |
| `drone.connect('COM5')` | Same, on a specific port |
| `drone.close()` | Disconnect and release the serial port |
| `drone.LinkStatus` | What answered during connect: `'ready'`, `'drone-not-ready'` (drone answered but isn't in its Ready state) or `'no-drone'` (controller answered, drone didn't). `connect` throws an error instead when nothing on the port answers like a CoDrone controller. |
| `drone.LinkMessage` | The same in plain words, with what to do about it |
| `CoDroneEDU.findPorts()` | Every serial port with a description (CoDrone controller, Bluetooth link, built-in serial port, ...), USB IDs where the OS reports them, and whether it is free |
| `CoDroneEDU.probe('COM5')` | Open a port briefly, count what the controller and drone send back, and close it. Nothing flies. |

`connect` raises the DTR and RTS lines when it opens the port, as pyserial does in Robolink's own library. If the controller answers but the drone doesn't, it switches the controller to LINK mode (the mode that relays the computer's packets to the drone) and asks again before giving up.

### Flight

| Method | What it does |
|--------|-------------|
| `drone.takeoff()` | Take off and hover. Waits until the drone reports it is airborne. |
| `drone.land()` | Land. Waits until the drone reports ready. |
| `drone.emergency_stop()` | Kill all motors immediately. The drone will fall. |
| `drone.hover(seconds)` | Send zero controls for the given duration. |
| `drone.sendControl(roll, pitch, yaw, throttle)` | Set control values directly, each from -100 to 100. Roll tilts left/right, pitch tilts forward/backward, yaw rotates, throttle goes up/down. |
| `drone.sendControlDuration(r, p, y, t, sec)` | Same as sendControl but sends repeatedly for the given number of seconds, then zeros out. |
| `drone.sendControlPosition(x, y, z, vel, heading, rotVel)` | Position mode command. x/y/z in meters, vel in m/s, heading/rotVel in degrees. |
| `drone.flip('front')` | Aerial flip. Options: front, rear, left, right. |
| `drone.reset_heading()` | Reset the yaw reference to the current orientation. |
| `drone.speed_change(level)` | Speed preset: 1 = slow, 2 = medium, 3 = fast. |

### Sensors

| Method | Returns |
|--------|---------|
| `drone.getState()` | Struct with `.modeFlight`, `.battery`, `.modeSystem`, etc. |
| `drone.get_battery()` | Integer 0 to 100. |
| `drone.get_attitude()` | `.roll`, `.pitch`, `.yaw` in degrees (int16). |
| `drone.get_range()` | `.left`, `.front`, `.right`, `.rear`, `.top`, `.bottom` in millimeters. The protocol has six slots, but the CoDrone EDU only has front and bottom range sensors; the other four don't carry readings. |
| `drone.get_motion()` | `.accelX/Y/Z`, `.gyroRoll/Pitch/Yaw`, `.angleRoll/Pitch/Yaw` — raw IMU data. |
| `drone.get_height()` | Bottom range sensor reading in mm. Shortcut for `get_range().bottom`. |
| `drone.get_trim()` | `.roll`, `.pitch`, `.yaw`, `.throttle` trim offsets. |

### LEDs

| Method | What it does |
|--------|-------------|
| `drone.set_drone_LED(r, g, b, brightness)` | Set the body LED. Each value 0 to 255. |
| `drone.drone_LED_off()` | Turn off the body LED. |
| `drone.controller_LED(r, g, b, brightness)` | Set the controller LED. |

### Buzzer

| Method | What it does |
|--------|-------------|
| `drone.play_note(noteIndex, durationMs)` | Play a musical note. Use `CoDroneEDU.noteIndex('A4')` to convert note names. |
| `drone.play_hz(freqHz, durationMs)` | Play a tone at a specific frequency in Hz. |
| `drone.buzzer_off()` | Stop the buzzer. |

### Note index helper

`CoDroneEDU.noteIndex('C4')` returns the scale index for middle C. Note names follow the pattern C, CS, D, DS, E, F, FS, G, GS, A, AS, B across octaves 1 through 8. "S" means sharp.


## CoDroneApp.m — flight control GUI

Run `CoDroneApp` to open the main window. It has six areas:

### Connection panel (top left)
Port dropdown with a refresh button. Connect and Disconnect buttons. The port list refreshes automatically when you click Connect, so you can plug in the controller after opening the app. Every port the computer reports is listed with what it is ("COM5  CoDrone controller", "COM1  built-in serial port", "COM6  Bluetooth link"), and the controller is selected automatically. On Windows the controller is recognized by its USB vendor ID (0483), read from the registry; on Linux from sysfs; on macOS it is the usbmodem port. After Connect, the status bar either confirms the connection or says which part didn't answer. Ports that another program already has open are marked "(in use)" and the status bar says so, rather than the port silently disappearing from the list. Disconnecting also closes the Mission Planner, since it shares the same connection.

### Flight panel (top center)
Takeoff, Land, E-Stop, and Mission Planner buttons. Speed preset dropdown (Slow / Medium / Fast) scales your control inputs by 40%, 70%, or 100%.

### Status panel (top right)
Battery percentage with color coded indicator (green above 30%, yellow 15-30%, red below 15%). Current flight mode. Live control readout showing the roll, pitch, yaw, and throttle values being sent.

### Attitude indicator (center left)
An artificial horizon that moves with the drone's actual IMU data. The sky/ground boundary tilts based on roll and shifts based on pitch. A roll pointer arc sits at the top, and the heading is shown at the bottom.

### Altitude plot (center)
Scrolling time series of the bottom range sensor. Updates at 5 Hz. Shows the last 200 samples.

### Sensor readouts (center right)
Live numbers for roll, pitch, yaw, height, front range distance, and three axis accelerometer data.

### LED control (bottom left)
Three sliders for red, green, and blue channels. A color preview swatch. Set and Off buttons. A row of seven preset color buttons for quick access.

### Data logging (bottom center)
Toggle button to start/stop recording. While active, every sensor poll (5 Hz) captures 14 fields: timestamp, battery, attitude (roll/pitch/yaw), height, front range, accelerometer (x/y/z), and your control inputs (roll/pitch/yaw/throttle). Export to CSV or MAT file with a file picker dialog.

### Keyboard controls (bottom right)
The keyboard legend is displayed here for reference. The actual bindings:

| Keys | Action |
|------|--------|
| W / S or Up / Down | Pitch forward / backward |
| A / D or Left / Right | Roll left / right |
| Q / E | Yaw left / right |
| Z / X | Throttle down / up |
| Space | Toggle takeoff / land |
| Escape | Emergency stop |
| 1 / 2 / 3 | Speed preset |

Keyboard input uses `WindowKeyPressFcn` so it works regardless of which button or slider has focus. Inputs ramp smoothly at about 0.4 seconds from zero to full deflection rather than snapping instantly.

### Gamepad support
Disabled by default to avoid deprecation warnings. To enable, find the GAMEPAD block near the top of CoDroneApp.m and uncomment the line for your MATLAB version. Left stick maps to roll/pitch, right stick to yaw/throttle.


## CoDroneMission.m — mission planner

Click the purple **Mission Planner** button in CoDroneApp after connecting, or launch standalone:

```matlab
drone = CoDroneEDU(); drone.connect();
CoDroneMission(drone)
```

### Text commands (top left)

Type natural language flight instructions into the text box. Separate commands with commas, semicolons, the word "then", or newlines. Click **Parse** to see the interpreted command list, then **Run Mission** to execute them in order. Click **ABORT** at any time to stop and hover.

Recognized commands:

**Movement:** fly forward, go backward, go left, go right, strafe left, strafe right, go up, climb, ascend, go down, descend, lower. Each needs a duration like "2 seconds" or "1.5s". Default is 1.5 seconds if omitted.

**Turning:** turn right, turn left, rotate right, rotate left, yaw left, yaw right. Accepts degrees ("90 degrees", "45 deg") or duration. "spin around" does a full 360.

**Hover:** hover, wait, stay. Default 2 seconds.

**Takeoff/Land:** takeoff, take off, land, stop, emergency stop.

**Tricks:** do a flip, flip front, flip rear, flip left, flip right.

**Modifiers:** Duration uses "2 seconds", "1.5s", "3 sec". Degrees uses "90 degrees", "45 deg". Power uses "at 70", "power 80", "speed 50" (range 10 to 100, default 50).

Example: `takeoff, fly forward 2s at 70, turn right 90 degrees, hover 1s, land`

### Waypoint grid (middle left)

A 10x10 grid from -5 to +5 in both axes. X is left/right, Y is forward/backward. The green triangle at the origin marks the start position.

Left click anywhere on the grid to place a waypoint. Right click near an existing waypoint to remove it. Waypoints are connected by lines and numbered in order.

On the right side of the grid panel is the waypoint list showing each point's coordinates and any pre-move actions. Below the list are editors for per-waypoint yaw and roll:

- **Yaw (deg):** the drone will rotate this many degrees before moving to this waypoint. Positive is right, negative is left. The duration field controls how long the rotation takes.
- **Roll pwr:** the drone will roll with this power before moving to this waypoint. Positive is right, negative is left. Use this for lateral adjustments before translating.

Select a waypoint in the list, set the yaw and/or roll values, and click **Apply to Selected**. When you fly the path, each waypoint's yaw and roll execute first, then the drone moves to the waypoint position.

**Seg time** and **Power** at the bottom control how long each movement segment takes and how much control authority to use. The actual duration scales with distance between waypoints.

### Patterns (top right)

Six preset autonomous flight patterns, each with full size buttons:

| Pattern | What it does |
|---------|-------------|
| Circle | Smooth circular path using sine/cosine modulation of roll and pitch. 24 steps. |
| Square | Four straight segments: forward, right, backward, left. |
| Figure-8 | Lissajous path with roll = sin(t) and pitch = sin(2t). 32 steps. |
| Spiral | Expanding circle. Radius grows linearly over 30 steps. |
| Triangle | Three segments at 120 degree angles. |
| Zigzag | Alternating left/right rolls with forward pitch. 6 segments. |

**Size (pwr)** controls the amplitude of control inputs (higher = bigger pattern). **Duration** controls total time. The drone should already be airborne before running a pattern. It hovers in place when the pattern finishes.

### Obstacle avoidance (dedicated panel, right side)

This feature has its own panel with clear status indicators so you always know whether it is active and what it will do.

**How to use it:**
1. Check "Enable Obstacle Avoidance."
2. The badge switches from red "OFF" to green "ACTIVE."
3. Set the threshold distance in millimeters (default 300 mm).
4. Choose the action from the dropdown.

**When it activates:** During any forward flight (mission, pattern, or background feature loop), the system polls the front range sensor at 10 Hz. If the reading drops below the threshold while the drone is pitching forward, the selected action fires.

**What each action does:**

| Action | Behavior |
|--------|----------|
| Stop (hover) | Zeros out forward pitch. The drone holds position. |
| Dodge right | Zeros forward pitch and adds a rightward roll to slide away. |
| Reverse | Flips the pitch sign so the drone backs away from the obstacle. |

**What you see in the panel:** A live readout of the front sensor distance updates every 100 ms. It turns green with "OK" when the path is clear, and red with "WARNING" when an object is within the threshold.

**Where it does and doesn't apply:** Obstacle avoidance runs during mission execution (text commands, waypoint paths, patterns) and during background autopilot (when altitude hold is active outside a mission). It does not override manual keyboard controls from CoDroneApp, since those run in a separate 20 Hz control loop. This is by design: if you are flying manually, you can see the drone and make your own decisions.

### Altitude hold (right middle)

Check the box to engage a PID controller on the bottom range sensor. Set the target height in millimeters. The controller adjusts throttle to maintain that height.

The PID gains are editable:
- **Kp** (proportional): how aggressively it corrects. Default 0.12.
- **Ki** (integral): corrects for steady state error that builds over time. Default 0.005.
- **Kd** (derivative): dampens oscillation by reacting to rate of change. Default 0.08.

Anti-windup is capped at +/-500 on the integral term. Throttle output is clamped to +/-60. These limits prevent the controller from overcorrecting after large disturbances.

Altitude hold runs during missions (overriding the throttle channel) and during idle flight via the 10 Hz background timer.

### Flight recorder (right middle)

Click **Record Flight** to start capturing every control command at 20 Hz (50 ms intervals). The counter shows how many samples have been stored. Click **Stop Rec** to finish.

Click **Replay** to execute the recorded commands in the same sequence and timing. The progress bar shows how far through the replay you are. Click ABORT to stop early.

Recording works during both mission execution and manual flight. Each sample stores timestamp, roll, pitch, yaw, and throttle values.

### Quick flight buttons (bottom left)

Takeoff, Land, E-Stop, Hover 3s, and Flip buttons for fast access without typing commands. These execute immediately.


## Protocol details

For anyone who wants to understand or extend the serial protocol:

The Smart Controller appears as a USB serial device (VID 0x0483, STMicroelectronics) at 57600 baud. It relays commands to the drone over 2.4 GHz RF.

Every packet follows this structure (little endian):

```
[0x0A] [0x55] [DataType] [PayloadLen] [From] [To] [Payload...] [CRC16lo] [CRC16hi]
```

The first two bytes are a fixed start marker. The next four bytes are the header. Then comes the payload (0 to 128 bytes), followed by a two byte CRC16.

The CRC uses a CCITT lookup table (256 entries) computed over the header and payload bytes. The `calcCRC16` method in CoDroneEDU.m implements this.

Common packet types:

| Hex | Name | Direction | Payload |
|-----|------|-----------|---------|
| 0x04 | Request | PC to drone | 1 byte: which data type to return |
| 0x10 | Control | PC to drone | 4 signed bytes: roll, pitch, yaw, throttle |
| 0x11 | Command | PC to drone | 2 bytes: command type + option |
| 0x40 | State | Drone to PC | 8 bytes including flight mode and battery |
| 0x41 | Attitude | Drone to PC | 6 bytes: roll, pitch, yaw as int16 |
| 0x44 | Motion | Drone to PC | 18 bytes: 9 int16 values (accel, gyro, angle) |
| 0x45 | Range | Drone to PC | 12 bytes: 6 int16 distance values |
| 0x21 | LightMode | PC to drone/controller | 6 bytes: mode, interval, R, G, B |
| 0x62 | Buzzer | PC to controller | 5 bytes: mode, frequency/note, duration |

The `From` field is always 0x70 (Base/PC). The `To` field is 0x10 (Drone) or 0x20 (Controller).


## Troubleshooting

**No serial ports found:** Windows isn't reporting the controller at all. Check that the controller is switched on with its screen lit, and that the USB cable carries data (some cables only carry power). In Device Manager it should appear under Ports (COM & LPT), usually as "USB Serial Device (COMx)". Unplug it, plug it back in, wait a couple of seconds, and click refresh.

**Port marked "(in use)":** Windows sees the controller, but another program has the port open. Common culprits are Blockly in a browser tab, a Python script that paired with the drone, or an older CoDroneApp window. Close whichever it is and click refresh. To clear anything MATLAB itself is still holding, land the drone and run:

```matlab
close all hidden
t = timerfindall; if ~isempty(t), stop(t); delete(t); end
clear all
```

Restarting MATLAB also releases the port.

**Connect fails, or the drone doesn't answer:** Disconnect in CoDroneApp, then run `CoDroneDiagnose` in the Command Window. It lists the serial ports, asks the controller and the drone to identify themselves, and ends each port with a RESULT line. Copy the whole printout if you need help. The messages, in CoDroneApp's status bar and in the diagnostic, mean:

| Message starts with | Meaning | What to do |
|---|---|---|
| "Nothing answered on COMx" | That port isn't the controller. Common on desktops, which have extra serial ports (a built-in COM1, Intel AMT, Bluetooth links). | Pick the port marked "CoDrone controller". The message names it when it can. |
| "COMx sends data, but not CoDrone packets" | Some other device is on that port. | Same as above. |
| "COMx is the CoDrone controller's port, but the controller sent nothing back" | Right port, silent controller. | Unplug the controller, switch it off and on, plug it back in. Try another USB port (not a hub). |
| "The controller on COMx answers, but the drone does not" | The controller is fine; the drone is off, flat, out of range, or paired with a different controller. | Turn the drone on, charge it, and pair it with this controller. If the message adds "JROTC-edition controller", that controller only pairs with JROTC drones. |
| "The drone answered on COMx but reports ..." | The drone is talking but stuck in a state such as Accident or Error. | Set it flat; if that doesn't clear it, turn it off and on. |

**Works on one computer but not another:** Swap the kits between the two computers. If the problem moves with the kit, it's the controller or drone (pairing, battery, edition). If it stays with the computer, it's that computer's ports; `CoDroneDiagnose` shows which.

**CRC errors in verbose mode:** Run `CoDroneEDU(Verbose=true)` to see hex dumps. If you see a lot of CRC mismatches, there may be a baud rate mismatch or a noisy USB connection. Try a different cable or USB port.

**ButtonMotion warning in console:** This is a MATLAB bug with toolbar-less figures. The current code includes workarounds (setting HandleVisibility, Pointer, and empty WindowButtonMotionFcn). If warnings still appear, they are cosmetic and don't affect operation. One side effect of the workaround: `close all` skips these windows because their handles are hidden. Close them with the window's X button, or use `close all hidden`.

**Gamepad warnings:** Gamepad auto-detection is disabled by default. If you uncomment it and get a vrjoystick deprecation warning, use `sim3d.io.Joystick(1)` instead (R2023a+).


## Files

| File | Lines | Purpose |
|------|-------|---------|
| CoDroneEDU.m | ~1,330 | Serial driver class |
| CoDroneApp.m | ~1,080 | Flight control GUI |
| CoDroneMission.m | ~820 | Mission planner GUI |
| CoDroneDiagnose.m | ~120 | Connection check |
| example_flight.m | ~130 | Standalone demo script |
| README.md | This file | |


## Limitations

- This is an unofficial tool. Robolink does not support MATLAB and the protocol could change in future firmware updates.
- The position mode command (`sendControlPosition`) is available but the drone's position hold accuracy depends on optical flow sensor conditions (surface texture, lighting).
- Flight recorder replay uses fixed 50 ms timing. If the original recording had irregular timing due to sensor reads or GUI updates, the replay won't match perfectly.
- The waypoint grid works in relative control space, not absolute position. The drone has no GPS and doesn't track its own coordinates. Waypoint flight is open loop: it sends roll and pitch at the specified power for a calculated duration and assumes the drone moves roughly the expected amount. Results vary with battery level, trim, and airflow.
