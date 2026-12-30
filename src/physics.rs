//! 1-D vertical rocket flight simulation: powered ascent, coast, apogee,
//! drogue/main descent, touchdown. Tuned for "good enough to plan a flight"
//! predictions, not a 6-DOF OpenRocket replacement.

use crate::flight_state::{FlightComputer, SensorSample};

pub const GRAVITY: f64 = 9.80665;

#[derive(Debug, Clone, Copy)]
pub struct Rocket {
    pub dry_mass_kg: f64,
    pub propellant_mass_kg: f64,
    pub total_impulse_ns: f64,
    pub burn_time_s: f64,
    pub diameter_mm: f64,
    pub drag_coefficient: f64,
    pub drogue_descent_mps: f64,
    pub main_descent_mps: f64,
    pub main_deploy_altitude_m: f64,
    /// Extra Cd*A exposed when the airbrakes are fully deployed, in m².
    /// Zero disables airbrakes entirely regardless of `target_apogee_m`.
    pub airbrake_max_cda_m2: f64,
    /// Apogee the airbrake controller tries to hold the rocket to during
    /// coast. Zero (or below the natural apogee) disables the controller.
    pub target_apogee_m: f64,
}

impl Rocket {
    pub fn frontal_area_m2(&self) -> f64 {
        let r = self.diameter_mm / 1000.0 / 2.0;
        core::f64::consts::PI * r * r
    }

    pub fn avg_thrust_n(&self) -> f64 {
        if self.burn_time_s > 0.0 {
            self.total_impulse_ns / self.burn_time_s
        } else {
            0.0
        }
    }

    #[allow(dead_code)] // documents the model; current loop recomputes mass per-step instead
    pub fn liftoff_mass_kg(&self) -> f64 {
        self.dry_mass_kg + self.propellant_mass_kg
    }
}

impl Default for Rocket {
    fn default() -> Self {
        Self {
            dry_mass_kg: 0.6,
            propellant_mass_kg: 0.12,
            total_impulse_ns: 80.0,
            burn_time_s: 1.6,
            diameter_mm: 54.0,
            drag_coefficient: 0.45,
            drogue_descent_mps: 18.0,
            main_descent_mps: 5.5,
            main_deploy_altitude_m: 180.0,
            airbrake_max_cda_m2: 0.0,
            target_apogee_m: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Environment {
    pub elevation_m: f64,
    pub temperature_c: f64,
    pub humidity_pct: f64,
    pub wind_mps: f64,
}

impl Default for Environment {
    fn default() -> Self {
        Self {
            elevation_m: 300.0,
            temperature_c: 20.0,
            humidity_pct: 40.0,
            wind_mps: 3.0,
        }
    }
}

/// International Standard Atmosphere (troposphere) ground pressure at
/// `elevation_m`, then air density including humidity via partial pressure
/// of water vapor (Tetens formula for saturation vapor pressure).
fn air_density(elevation_m: f64, altitude_agl_m: f64, temperature_c: f64, humidity_pct: f64) -> f64 {
    const LAPSE_RATE: f64 = 0.0065; // K/m
    const SEA_LEVEL_PRESSURE: f64 = 101325.0; // Pa
    const SEA_LEVEL_TEMP: f64 = 288.15; // K
    const R_DRY: f64 = 287.058; // J/(kg*K)
    const R_VAPOR: f64 = 461.495; // J/(kg*K)
    const G: f64 = GRAVITY;
    const M_AIR: f64 = 0.0289644; // kg/mol
    const R_UNIV: f64 = 8.3144598;

    let h = elevation_m + altitude_agl_m;
    let exponent = (G * M_AIR) / (R_UNIV * LAPSE_RATE);
    let pressure = SEA_LEVEL_PRESSURE * (1.0 - LAPSE_RATE * h / SEA_LEVEL_TEMP).powf(exponent);

    let temp_k = (temperature_c + 273.15) - LAPSE_RATE * altitude_agl_m;
    let temp_k = temp_k.max(200.0);

    // Tetens formula, saturation vapor pressure in Pa.
    let sat_vapor_pa = 610.78 * 10f64.powf((7.5 * temperature_c) / (237.3 + temperature_c));
    let vapor_pa = (humidity_pct / 100.0).clamp(0.0, 1.0) * sat_vapor_pa;
    let dry_pa = (pressure - vapor_pa).max(0.0);

    dry_pa / (R_DRY * temp_k) + vapor_pa / (R_VAPOR * temp_k)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Boost,
    Coast,
    Drogue,
    Main,
    Landed,
}

impl Phase {
    pub fn label(self) -> &'static str {
        match self {
            Phase::Boost => "BOOST",
            Phase::Coast => "COAST",
            Phase::Drogue => "DROGUE",
            Phase::Main => "MAIN",
            Phase::Landed => "LANDED",
        }
    }
}

#[derive(Debug, Clone, Copy)]
#[allow(dead_code)] // velocity/accel traces kept for a future chart toggle
pub struct Sample {
    pub t_s: f64,
    pub altitude_m: f64,
    pub velocity_mps: f64,
    pub accel_g: f64,
    pub airbrake_pct: f64,
    pub phase: Phase,
}

#[derive(Debug, Clone)]
pub struct FlightResult {
    pub samples: Vec<Sample>,
    pub apogee_m: f64,
    pub time_to_apogee_s: f64,
    pub burnout_altitude_m: f64,
    pub burnout_velocity_mps: f64,
    pub max_velocity_mps: f64,
    pub max_accel_g: f64,
    pub landing_velocity_mps: f64,
    pub total_flight_time_s: f64,
    /// Timestamp at which the simulated flight computer firmware (ported
    /// `FlightComputer`) declared each state, if reached.
    pub fc_state_times: Vec<(&'static str, f64)>,
    /// Peak airbrake deployment fraction reached during coast (0.0 if the
    /// controller never engaged, e.g. airbrakes disabled or already under
    /// the target apogee).
    pub max_airbrake_pct: f64,
}

pub fn simulate(rocket: &Rocket, env: &Environment) -> FlightResult {
    const DT: f64 = 0.005;
    const MAX_T: f64 = 600.0;

    let area = rocket.frontal_area_m2();
    let mut t = 0.0;
    let mut altitude = 0.0_f64;
    let mut velocity = 0.0_f64;
    let mut mass;

    let mut apogee_m = 0.0;
    let mut time_to_apogee_s = 0.0;
    let mut burnout_altitude_m = 0.0;
    let mut burnout_velocity_mps = 0.0;
    let mut max_velocity_mps = 0.0;
    let mut max_accel_g = 0.0_f64;
    let mut landing_velocity_mps = 0.0;
    let mut max_airbrake_pct = 0.0_f64;

    let mut samples = Vec::with_capacity((MAX_T / DT) as usize / 20 + 8);
    let mut phase = Phase::Boost;
    let mut reached_apogee = false;

    let mut fc = FlightComputer::default();
    let mut fc_state_times: Vec<(&'static str, f64)> = Vec::new();
    let mut last_fc_label = fc.state().label();

    let sample_stride = 4; // decimate stored samples for the chart/export
    let mut step: u64 = 0;

    while t < MAX_T {
        let thrust = if t < rocket.burn_time_s - 1e-9 {
            rocket.avg_thrust_n()
        } else {
            0.0
        };

        if t < rocket.burn_time_s - 1e-9 {
            let burn_frac = (t / rocket.burn_time_s).min(1.0);
            mass = rocket.dry_mass_kg + rocket.propellant_mass_kg * (1.0 - burn_frac);
        } else {
            mass = rocket.dry_mass_kg;
        }

        let rho = air_density(env.elevation_m, altitude.max(0.0), env.temperature_c, env.humidity_pct);

        // Airbrake controller: only usable past burnout and before apogee.
        // Proportional on a ballistic (no-further-drag) apogee estimate,
        // which is what a real flight computer can cheaply predict in real
        // time from current altitude/velocity.
        const AIRBRAKE_PROPORTIONAL_BAND_M: f64 = 40.0;
        let airbrake_deployment = if phase == Phase::Coast
            && velocity > 0.0
            && rocket.airbrake_max_cda_m2 > 0.0
            && rocket.target_apogee_m > 0.0
        {
            let predicted_apogee_m = altitude + velocity * velocity / (2.0 * GRAVITY);
            let error_m = predicted_apogee_m - rocket.target_apogee_m;
            (error_m / AIRBRAKE_PROPORTIONAL_BAND_M).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if airbrake_deployment > max_airbrake_pct {
            max_airbrake_pct = airbrake_deployment;
        }
        let airbrake_cda_m2 = rocket.airbrake_max_cda_m2 * airbrake_deployment;

        let drag_force = if matches!(phase, Phase::Boost | Phase::Coast) {
            let total_cda = rocket.drag_coefficient * area + airbrake_cda_m2;
            0.5 * rho * velocity * velocity * total_cda * velocity.signum()
        } else {
            // Under canopy: back-solve an effective Cd*A from the desired
            // terminal velocity so descent still integrates like real drag.
            let target_v = if matches!(phase, Phase::Drogue) {
                rocket.drogue_descent_mps
            } else {
                rocket.main_descent_mps
            };
            let target_v = target_v.max(0.5);
            let cda_eff = 2.0 * mass * GRAVITY / (rho * target_v * target_v);
            0.5 * rho * velocity * velocity * cda_eff * velocity.signum()
        };

        let weight = mass * GRAVITY;
        let net_force = thrust - weight - drag_force;
        let accel = net_force / mass;

        velocity += accel * DT;
        altitude += velocity * DT;
        t += DT;

        if altitude < 0.0 {
            if matches!(phase, Phase::Main) {
                landing_velocity_mps = velocity.abs();
            }
            altitude = 0.0;
            velocity = 0.0;
        }

        if altitude > apogee_m {
            apogee_m = altitude;
            time_to_apogee_s = t;
        }
        if velocity.abs() > max_velocity_mps {
            max_velocity_mps = velocity.abs();
        }
        let accel_g = (accel + GRAVITY) / GRAVITY; // includes +1g baseline like a real accelerometer
        if accel_g.abs() > max_accel_g {
            max_accel_g = accel_g.abs();
        }

        // Record boost-phase state before the phase machine advances, so
        // burnout velocity/altitude reflect the final powered step.
        if phase == Phase::Boost {
            burnout_velocity_mps = velocity;
            burnout_altitude_m = altitude;
        }

        // Phase transitions. The burn-time comparisons carry a small epsilon
        // because `t` is accumulated in floating point (e.g. 320 iterations of
        // `t += 0.005` sums to 1.5999999999999879, which is < 1.6 and would
        // otherwise leave the motor burning for one spurious extra step).
        phase = match phase {
            Phase::Boost if t >= rocket.burn_time_s - 1e-9 => Phase::Coast,
            Phase::Coast if velocity <= 0.0 && !reached_apogee => {
                reached_apogee = true;
                Phase::Drogue
            }
            Phase::Drogue if altitude <= rocket.main_deploy_altitude_m && velocity < 0.0 => Phase::Main,
            Phase::Main if altitude <= 0.001 => Phase::Landed,
            other => other,
        };

        // Feed the ported firmware state machine with simulated telemetry
        // (accel_g with the +1g baseline removed, per its own doc comment).
        let fc_sample = SensorSample {
            accel_g: (accel_g - 1.0) as f32,
            altitude_m: altitude as f32,
        };
        let fc_state = fc.update(fc_sample);
        if fc_state.label() != last_fc_label {
            fc_state_times.push((fc_state.label(), t));
            last_fc_label = fc_state.label();
        }

        step += 1;
        if step % sample_stride == 0 || phase == Phase::Landed {
            samples.push(Sample {
                t_s: t,
                altitude_m: altitude,
                velocity_mps: velocity,
                accel_g,
                airbrake_pct: airbrake_deployment * 100.0,
                phase,
            });
        }

        if phase == Phase::Landed {
            break;
        }
    }

    let total_flight_time_s = t;

    FlightResult {
        samples,
        apogee_m,
        time_to_apogee_s,
        burnout_altitude_m,
        burnout_velocity_mps,
        max_velocity_mps,
        max_accel_g,
        landing_velocity_mps,
        total_flight_time_s,
        fc_state_times,
        max_airbrake_pct: max_airbrake_pct * 100.0,
    }
}
