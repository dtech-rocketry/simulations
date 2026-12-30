//! Port of `flight-computer-2026-27`'s `flight::FlightComputer` state machine
//! (idle -> armed -> burn -> coast -> descent -> landed), kept logically
//! identical to `../flight-computer-2026-27/src/flight.rs` so the simulator
//! shows how the real firmware would react to the simulated telemetry.
//!
//! Reimplemented here (rather than depending on that crate directly) because
//! its `Cargo.toml` pulls in `esp-hal`/`esp-rtos`, which only build for the
//! `xtensa-esp32s3` target and won't compile for a host TUI binary.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)] // kept for parity with the firmware's full state enum
pub enum FlightState {
    Idle,
    Armed,
    Burn,
    Coast,
    Descent,
    Landed,
}

impl FlightState {
    pub const fn label(self) -> &'static str {
        match self {
            FlightState::Idle => "IDLE",
            FlightState::Armed => "ARMED",
            FlightState::Burn => "BURN",
            FlightState::Coast => "COAST",
            FlightState::Descent => "DESCENT",
            FlightState::Landed => "LANDED",
        }
    }
}

const DEBOUNCE_SAMPLES: u8 = 5;

const BURN_START_ACCEL_G: f32 = 2.0;
const BURN_END_ACCEL_G: f32 = 0.5;
const LANDED_ACCEL_G: f32 = 0.2;

#[derive(Debug, Clone, Copy)]
pub struct SensorSample {
    pub accel_g: f32,
    pub altitude_m: f32,
}

pub struct FlightComputer {
    state: FlightState,
    peak_altitude_m: f32,
    debounce_count: u8,
}

impl Default for FlightComputer {
    fn default() -> Self {
        Self {
            state: FlightState::Armed,
            peak_altitude_m: 0.0,
            debounce_count: 0,
        }
    }
}

impl FlightComputer {
    pub fn state(&self) -> FlightState {
        self.state
    }

    pub fn update(&mut self, sample: SensorSample) -> FlightState {
        if sample.altitude_m > self.peak_altitude_m {
            self.peak_altitude_m = sample.altitude_m;
        }

        let candidate = next_state(self.state, sample, self.peak_altitude_m);

        if candidate == self.state {
            self.debounce_count = 0;
            return self.state;
        }

        self.debounce_count += 1;
        if self.debounce_count >= DEBOUNCE_SAMPLES {
            self.state = candidate;
            self.debounce_count = 0;
        }

        self.state
    }
}

fn next_state(current: FlightState, sample: SensorSample, peak_altitude_m: f32) -> FlightState {
    match current {
        FlightState::Idle => FlightState::Idle,
        FlightState::Armed => {
            if sample.accel_g > BURN_START_ACCEL_G {
                FlightState::Burn
            } else {
                FlightState::Armed
            }
        }
        FlightState::Burn => {
            if sample.accel_g < BURN_END_ACCEL_G {
                FlightState::Coast
            } else {
                FlightState::Burn
            }
        }
        FlightState::Coast => {
            if sample.altitude_m < peak_altitude_m - 1.0 {
                FlightState::Descent
            } else {
                FlightState::Coast
            }
        }
        FlightState::Descent => {
            if sample.accel_g.abs() < LANDED_ACCEL_G && sample.altitude_m < 2.0 {
                FlightState::Landed
            } else {
                FlightState::Descent
            }
        }
        FlightState::Landed => FlightState::Landed,
    }
}
