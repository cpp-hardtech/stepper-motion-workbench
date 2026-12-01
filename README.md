# Stepper Motion Workbench

Stepper Motion Workbench is an embedded C++ library for driving stepper drivers
through STEP and DIR signals. It queues pulse commands ahead of the timer
peripherals and provides acceleration ramps, timed segments, and coordinated
multi-axis movement.

## Host build

On Linux with GCC or Clang, install CMake 3.20 or newer and a C++17 compiler.

```sh
git clone https://github.com/cpp-hardtech/stepper-motion-workbench.git
cd stepper-motion-workbench
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Run `./build/tests/host/test_29 --command-csv` from the repository root to add
`test_29.commands.csv` to the simulated square trace. Each row records the
start and end of a paired command in 16 MHz ticks, signed step deltas, and both
end positions.

The tests use a simulated stepper queue. They exercise ramp calculations,
position tracking, timed moves, coordinated paths, and the ESP32 I2S and RMT
pulse encoders without connecting a motor. To run the timed-move example
against the simulator and see its output, use
`ctest --test-dir build -V -R '^test_29$'`.

### Check a timed recipe on the host

Save a two-axis recipe as CSV with the header `x_delta,y_delta,ticks` and one
segment per row. The checker accepts UTF-8 CSV with or without a byte order
mark (BOM) at the start of the file.

```csv
x_delta,y_delta,ticks
8,3,32000
```

Run `./build/tests/host/stepper_timed_check recipe.csv`. The checker feeds each
segment to `FasTimed::addDeltaExact()` and drains both simulated axis queues.
It reports the segment count, total ticks, and final X and Y positions when the
whole recipe passes. A rejected segment produces a line number and a nonzero
exit status.

Each axis delta is a signed integer from −128 to 128 steps and accepts a leading
`+` for nonnegative values. The shared duration is an integer from 3200 to
65535 ticks at 16 MHz. Use plain, unquoted fields without spaces. The simulator
starts at (0, 0) with an 80-tick minimum step period and an acceleration of
100,000,000 steps/s² per axis. These are fixed
simulation settings. Use the results to check exact queue timing in that
profile.

Use `./build/tests/host/stepper_timed_check --trace-csv recipe.csv` to print
one CSV row per command consumed by the simulator. Rows include the recipe
line number, axis, cumulative start and end ticks, signed step delta, and end
position. Within each recipe line, X commands come first, followed by Y
commands. An axis can split a segment into several commands or emit a
zero-step dwell. If a later recipe line fails, the CSV retains the commands
from earlier validated segments and the checker exits with an error.

### Generate host simulation traces

Enable `STEPPER_MOTION_HOST_TRACES` to generate HTML traces from the FasNAxis
simulator using CTest.

```sh
cmake -S . -B build-trace -DCMAKE_BUILD_TYPE=Debug -DSTEPPER_MOTION_HOST_TRACES=ON
cmake --build build-trace --target test_26
ctest --test-dir build-trace -R '^test_26$' --output-on-failure
```

The trace run writes `F5.html` and `F8.html` under
`build-trace/tests/host/naxis-traces/tests/out/`. The associated gnuplot files
are in `build-trace/tests/host/naxis-traces/`. The HTML option defaults to off.

## ESP32 quick start

The [ESP-IDF example](firmware/esp32/) builds against this checkout as a local
component. Use an ESP-IDF 5.x environment, version 5.3 or newer, with the
`esp32` target tools installed.

```sh
cd firmware/esp32
idf.py set-target esp32
idf.py build
idf.py -p PORT flash monitor
```

The example commands 200 steps with GPIO 17 for STEP, GPIO 18 for DIR, and
GPIO 26 for active-low ENABLE. Adjust the pins and enable polarity in
[main.cpp](firmware/esp32/main/main.cpp) for your board and driver. Connect the
signals and common ground to a compatible external stepper driver. The serial
monitor reports the commanded position from the step queue.

To use the library in an existing ESP-IDF application, add the checkout to
`EXTRA_COMPONENT_DIRS` before including the ESP-IDF project CMake file. In an
Arduino project, install this checkout as a local library named
`StepperMotionWorkbench` and open [UsageExample](examples/UsageExample/UsageExample.ino).

## API

Use `FasTimed::status()` for read-only monitoring of staged work, axis queues,
and latched stop, error, or underrun states. Call `pump()` to feed the queues and
detect new events.

- [StepperMotionEngine](src/StepperMotionEngine.h) binds a STEP output to a
  driver queue and manages steppers.
- [StepperMotion](src/StepperMotion.h) sets speed and acceleration, starts
  point-to-point and continuous moves, and queues step or pause commands.
  `getLastPendingCommand()` reads the period, step count, and direction of
  the tail command still waiting in the software queue.
- [FasTimed](src/FasTimed.h) queues coordinated deltas, absolute waypoints,
  and shared dwells. Use `addDeltaExact()` or `addWaypointExact()` to require exact
  tick durations, and `actualTicks64()` to report the committed duration of long
  streams. Use `availableChunks()` to check how many planner slots are free before
  refilling a stream. [FasNAxis](src/FasNAxis.h) plans coordinated motion along
  waypoints.
- [Examples](examples/) include single-axis, timed, and multi-axis sketches.
  Backend availability and usable pins depend on the board and SDK.

Use `FasNAxis::plannedPosition(axis)` to read the last accepted absolute
waypoint coordinate in steps, even before it has been fed to the axis queue.
Synchronizing or setting the current position establishes a new endpoint.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

MIT. See [LICENSE](LICENSE)
