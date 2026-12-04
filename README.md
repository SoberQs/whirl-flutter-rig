# Whirl Flutter Rig

Live data acquisition and offline plotting tools for the HELIC whirl-flutter
rig. The live interface displays pitch, yaw, the pitch–yaw orbit, rotor speed,
and a switchable live angle spectrum, provides manual and closed-loop motor
control, and can save complete acquisitions as CSV files. Saved captures can
then be inspected interactively or exported as PNG, PDF, or SVG figures.

## HELIC-DAQ dependency

This project uses the Julia interface provided by
[`dawbarton/helic-daq`](https://github.com/dawbarton/helic-daq). The Julia
package is located in the upstream repository's `host-julia/` directory.

The upstream repository is included as the `helic-daq` Git submodule and is
pinned to release `v0.3.0`, commit
[`3dbe99619c3066e8a24e75b46b99e7e68acef566`](https://github.com/dawbarton/helic-daq/commit/3dbe99619c3066e8a24e75b46b99e7e68acef566).

Clone this project and initialise the submodule in one step:

```sh
git clone --recurse-submodules \
    https://github.com/SoberQs/whirl-flutter-rig.git
```

If the project has already been cloned without its submodule, run the
following command from the project root:

```sh
git submodule update --init --recursive
```

## Requirements

- Julia 1.10 or later
- Git
- A graphical environment that supports GLMakie
- Access to the HELIC-DAQ hardware network for live acquisition

## Environment setup

Run the following command from the project root:

```sh
julia --project=. -e '
using Pkg
Pkg.develop(path="helic-daq/host-julia")
Pkg.instantiate()
Pkg.precompile()
'
```

This links the `HelicDAQ` source tree from the pinned submodule, installs the
GLMakie and CairoMakie plotting backends, and precompiles the environment.

To verify that Julia is loading the expected package:

```sh
julia --project=. -e '
using HelicDAQ, GLMakie
println("HelicDAQ source: ", pathof(HelicDAQ))
println("HelicDAQ version: ", pkgversion(HelicDAQ))
println("GLMakie version: ", pkgversion(GLMakie))
'
```

## Live GUI

Start the GUI with simulated data, without connecting to acquisition hardware:

```sh
julia --project=. src/gui.jl --demo
```

Connect to the default device address, `192.168.1.238`:

```sh
julia --project=. src/gui.jl
```

The device address, stream decimation, and visible time window can be
specified explicitly:

```sh
julia --project=. src/gui.jl \
    --host 192.168.1.238 --decimation 2 --window 20
```

The button below the lower-left plot switches between rotor speed and a live
pitch/yaw FFT. The spectrum uses the most recent 10 seconds, removes each
angle's mean, applies a Hann window, and displays single-sided amplitudes. Set
the horizontal-axis upper limit in the **FFT max [Hz]** box while acquisition
is running and press Enter; the requested value is limited automatically to
the stream's Nyquist frequency. Missing streamed samples are linearly
interpolated onto the known sample clock before transforming. The pitch–yaw
orbit uses yaw on the horizontal axis and pitch on the vertical axis.

On macOS, `run_gui.command` can also be opened directly from Finder. Pass
`--demo` when launching it from Terminal to use simulated input:

```sh
./run_gui.command --demo
```

The GUI opens a `*.csv.partial` file in the project-level `captures/`
directory when acquisition starts, appends samples as they arrive, and flushes
the file once per second. It therefore keeps only the fixed live-plot window in
RAM. **Save CSV** flushes and closes the current file, renames it atomically to
`*.csv`, and, if acquisition is still running, immediately starts a new
`*.csv.partial` recording. **Pause + Disarm** and a normal window close also
finalise the current CSV. **Clear** only clears the in-memory plot while
acquisition is running; it never deletes or truncates recorded data.

An application or graphics-driver crash can leave a `*.csv.partial` file.
After restarting the GUI, press **Recover crash files**. Recovery copies the
consecutive complete rows with parseable columns and increasing
`sample_index` values to `*_recovered.csv`. A possibly incomplete final row is
discarded. The original bytes are retained by renaming the source to
`*.csv.partial.original`; recovery never overwrites an existing CSV. Files
whose header is invalid or which contain no complete data rows are left
untouched and reported as failures.

Each capture row also records the most recent dual-servo snapshot in
`servo1_angle_deg`, `servo2_angle_deg`, `servo_target_deg`,
`servo_temperature_c`, `servo_voltage_v`, and `servo_state`. Servo telemetry
is polled at approximately 2 Hz and repeated across the higher-rate DAQ rows
until the next snapshot. If the servo pair is not online, all six fields are
written as zero. Use `servo_state` to distinguish that case from a real
zero-degree position: bits `0x01` and `0x04` indicate that IDs 1 and 2 are
online, respectively.

### Motor operation

The GUI requires motor-control firmware whose discovered sources include
`rpm_target_used`, `ctrl_saturated`, and `esc_throttle`, and whose parameters
include `arm`, `safety`, `ctrl_mode`, `ctrl_manual`, `ctrl_kp`, `ctrl_ki`,
`ctrl_ramp`, and `target_coeffs`. It deliberately starts every new connection
disarmed with zero manual throttle and a zero RPM target.

1. Start acquisition and confirm that the live RPM and encoder signals are
   plausible.
2. Select the fitted motor profile, then select **Manual** or **Closed loop**
   while disarmed. In closed-loop mode, enter `0` or a value inside the
   profile's displayed configured RPM range and press Enter.
3. Press **ARM**. Manual mode can only be armed at 0%; closed-loop mode can
   only be armed with a non-zero target.
4. In manual mode, use the Up and Down arrow keys for the selected profile's
   displayed throttle step. Key repeat is rate-limited to 20 commands per
   second, and the profile limits the largest GUI command. In closed-loop mode, the MCU adjusts
   throttle and indicates when the requested speed is unreachable at the safe
   output limit.
5. Press Space or **STOP / DISARM** at any time. Pause, window closure, stream
   failure, and control-link closure also disarm the firmware.

### Servo operation

The GUI requires dual-servo firmware exposing `servo_offset_deg`,
`servo_enable`, `servo_align`, `servo_state`, both
`servo_position_deg`/`servo2_position_deg`, `servo_voltage_v`,
`servo_temperature_c`, `servo_status`, the two-element `servo_limits_deg`, and
the edge-triggered `servo_fast_target_deg`. Both servos start with torque off;
they must have distinct IDs 1 and 2 before normal operation.

1. Leave the U-shaped linkage detached. Start acquisition and confirm the
   servo line reports both IDs online, plausible voltage and temperature, and
   packed status `0x0000`.
2. Click **ALIGN SERVOS (rod detached)**. Wait until the line reports
   `ALIGNED` and both logical positions are near 0 degrees, then install the
   linkage without rotating either horn. The pictured mirrored installation
   is configured so servo 2 receives the opposite raw direction.
3. Press **J** for a negative 0.5-degree synchronous step or **K** for a
   positive 0.5-degree synchronous step. Key repeat is limited to 20 commands
   per second.
4. Enter one angle in **Fast target** and press Enter to command both servos at
   the maximum SMS/STS speed and acceleration values. This is an immediate
   motion command, not merely a saved value. The GUI and MCU both reject
   targets outside the fixed ±100-degree hard range. Space releases torque.

The ±100-degree hard range does not prove that the fitted linkage has adequate
clearance. Establish safe travel with slow J/K movements before using the fast
target, and do not enter a large step while anyone is touching the mechanism.
5. Press Space or **STOP / DISARM** to release both servo torques as well as
   stopping the rotor drive. Pause and window closure do the same. Alignment
   is then invalidated and must be repeated before J/K is accepted. While
   enabled, the GUI refreshes the firmware lease twice per second; loss of the
   control link releases both torques after approximately two seconds.

Keyboard commands are ignored while a text box has focus. Perform the first
synchronised movement with the linkage detached, both horns unloaded, the
mechanism restrained, and the 6 V supply disconnect within reach. If the two
horns rotate in opposite physical linkage directions, do not attach the rod;
correct `SERVO_DIRECTIONS` in the firmware configuration first.

The GUI reads the MCU's `arm` and `safety` parameters twice per second. Its
`ARMED`, `DISARMED`, and `TRIPPED` text therefore reflects the firmware safety
gate rather than only the last button press. A trip commands minimum output;
the GUI reports the transition and requires the operator to inspect RPM
feedback and overspeed diagnostics before re-arming.

Keyboard motor commands are ignored while either text box has focus. The GUI
is a host interface, not the safety authority: firmware clamps the actual
output and applies its feedback-loss and overspeed trips. Do not connect or
power a motor until the ESC wiring, PWM endpoints, throttle-range calibration,
rotation direction, and ordered bring-up in the firmware repository's
`notes.md` have been completed.

### Motor profiles

`motor_profiles.toml` holds versioned host operating profiles. A profile names
the motor, ESC, and tested supply, configures the RPM and manual-throttle
envelope exposed by the GUI, and applies `ctrl_kp`, `ctrl_ki`, and `ctrl_ramp`
while disarmed. Its feedback and ESC fields document the matching compiled
firmware profile; they are not writable safety overrides.

The checked-in MN2806 profile exposes 2000--6000 RPM closed loop, 1% keyboard
steps, and up to 90% manual throttle. This configured range is wider than the
16.5 V hardware
evidence recorded on 2026-08-24, which reached 3000 RPM closed loop and 20%
manual throttle; the untested portion must therefore remain an explicit
bring-up activity. Add a separately evidenced `[[profiles]]` entry before
using a different motor. A motor needing a lower overspeed limit or different
feedback timing also requires a firmware configuration change and a new
hardware test; editing the GUI profile alone cannot weaken the MCU's 6500 RPM
trip.

The default profile is now the CINE66 KV925, AIR 40A, 25 V combination with the
fitted 8×6 propeller. Its still-air hardware envelope is 2000--6000 RPM and
1130--1294 us (approximately 3.57--23.10% manual throttle). Each arrow-key
press changes the ESC command by one physical microsecond (about 0.119%
throttle), which is the finest useful step with the current
integer-microsecond firmware mapping. Loaded PI gains reach and hold the
configured target band in approximately 2.0--3.1 s at the tested endpoints.
This evidence does not cover a different propeller, wind-tunnel aerodynamic
load, supply current or droop, temperature, or vibration; create and test a
separate profile rather than widening this one for those conditions.

The earlier no-propeller CINE66 profile remains available. Its configured 90%
manual ceiling is intentionally wider than its 5.48% hardware evidence and is
therefore a supervised bring-up setting, not a verified operating limit. The
currently flashed firmware starts its missing-feedback timer at 15% throttle.
That covers only the upper part of the loaded profile and none of the unloaded
profile, so low-speed physical feedback-loss protection remains outstanding.

The CSV format records raw `adc0_voltage`, `wind_valid`, and filtered
`wind_speed_mps`, with `wind_speed_mps` immediately before `rpm`, followed by
`rpm_target`, `esc_throttle`, `ctrl_saturated`, the five servo values described
above, and `servo_state`. Wind speed is derived from `adc0` using the sensor's
0--5 V = 0--15 m/s calibration. `wind_valid` is zero when the row's raw voltage
is outside 0--5 V or the packet estimate is being held as a physically
implausible transient.

For each received packet, the GUI takes the median of in-range samples. A
change exceeding 5 m/s per second plus a 0.05 m/s noise allowance must persist
for 0.30 s before the estimator follows it at the configured slew limit. An
elapsed-time-normalised EWMA with a 0.10 s time constant then smooths accepted
values. This rejects the observed 5 ms and 0.20 s downward dropouts without
turning them into a sustained low bias. The live display prefixes the value
with `(HOLD)` while its latest raw row or packet estimate is invalid.

`src/plot.jl` remains compatible with older five-column, eight-column,
14-column, and earlier wind captures, returning zero/false for diagnostic
fields that were not present. Use `--plot wind` to plot the filtered wind-speed
column, or `--plot adc0` to plot raw ADC0 differential voltage with rejected
samples highlighted. For a direct comparison, use `--plot adc0,wind`.

Run the GUI-side validation and CSV compatibility tests with:

```sh
julia --project=. test/runtests.jl
```

## Offline plotting

Plot a saved CSV interactively by omitting the output path:

```sh
julia --project=. src/plot.jl \
    captures/whirl_capture_20260723_132504_521.csv
```

Provide an output path to save the plot without opening a window:

```sh
julia --project=. src/plot.jl \
    captures/whirl_capture_20260723_132504_521.csv plot.png
```

Select one or more panels with `--plot`. The accepted names are `angles`,
`rpm`, `pitch-yaw`, and `esc`; comma-separated names and repeated `--plot`
options are both supported:

```sh
julia --project=. src/plot.jl captures/example.csv --plot rpm
julia --project=. src/plot.jl captures/example.csv \
    --plot angles,pitch-yaw --output angles-and-orbit.png
```

Restrict the plot to an inclusive capture-time interval with `--start` and
`--end` (in seconds). Either bound may be omitted:

```sh
julia --project=. src/plot.jl captures/example.csv \
    --plot rpm --start 60 --end 120
```

PNG, PDF, and SVG output formats are supported. PNG output uses GLMakie, while
PDF and SVG output use CairoMakie for native vector rendering.

```sh
julia --project=. src/plot.jl captures/example.csv plot.pdf
julia --project=. src/plot.jl captures/example.csv plot.svg
```
