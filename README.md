# simulations

`flight-sim`: a terminal UI that simulates a model rocket flight (1-D vertical:
boost, coast, apogee, drogue, main, touchdown) and predicts time-of-flight,
apogee, max velocity/acceleration, and landing speed. Rocket and environment
parameters (mass, impulse, burn time, diameter, Cd, chute descent rates,
elevation, temperature, humidity, wind) are all tweakable live.

It also runs a host-side port of `../flight-computer-2026-27`'s `FlightState`
state machine against the simulated telemetry, so you can see when the real
firmware (with its debounce + accel/altitude thresholds) would actually call
burnout/apogee/landing versus the true physics.

## Run

```bash
cargo run --release
```

Controls: `↑`/`↓` select a parameter, `←`/`→` adjust it (hold `Shift` for a
10x step), `r` reset to defaults, `q` quit.

## Compare a simulation with recorded telemetry

Press **e** to export the current result to a timestamped CSV in the working
directory. For a default run without the terminal UI use
`cargo run --locked -- --export flight.csv` with a new filename.
Choose **Compare CSV** on launch-dashboard or **Compare** in flight-data-analysis.
The file marks simulation explicitly and maps drogue and main to descent.
Simulated brake percentage is separate from measured encoder counts.

CI also builds the Linux x64 release executable and bundles the sample
trace and README in a commit-labelled artifact. After extracting, run
`chmod +x target/release/flight-sim` if needed. The sample trace works
with the launch-dashboard loopback rehearsal and offline flight review.

## Acceleration units

The dashboard CSV now exports vertical acceleration with the 1 g baseline
removed as accel_g. The original acceleration including that baseline is
preserved in specific_force_g. Earlier exports used the latter convention
for accel_g. Generate a new trace for comparisons across versions.
The separate darc-system harness compares the simulator observer to the
actual firmware state code on a common input stream.
