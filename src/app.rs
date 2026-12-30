use crate::physics::{self, Environment, FlightResult, Rocket};

pub struct ParamSpec {
    pub label: &'static str,
    pub unit: &'static str,
    pub step: f64,
    pub min: f64,
    pub max: f64,
    pub get: fn(&App) -> f64,
    pub set: fn(&mut App, f64),
}

pub struct App {
    pub rocket: Rocket,
    pub env: Environment,
    pub selected: usize,
    pub result: FlightResult,
    pub should_quit: bool,
}

macro_rules! rocket_param {
    ($field:ident) => {
        (|app: &App| app.rocket.$field, |app: &mut App, v: f64| app.rocket.$field = v)
    };
}

macro_rules! env_param {
    ($field:ident) => {
        (|app: &App| app.env.$field, |app: &mut App, v: f64| app.env.$field = v)
    };
}

pub fn params() -> Vec<ParamSpec> {
    let (dry_g, dry_s) = rocket_param!(dry_mass_kg);
    let (prop_g, prop_s) = rocket_param!(propellant_mass_kg);
    let (imp_g, imp_s) = rocket_param!(total_impulse_ns);
    let (burn_g, burn_s) = rocket_param!(burn_time_s);
    let (dia_g, dia_s) = rocket_param!(diameter_mm);
    let (cd_g, cd_s) = rocket_param!(drag_coefficient);
    let (drogue_g, drogue_s) = rocket_param!(drogue_descent_mps);
    let (main_g, main_s) = rocket_param!(main_descent_mps);
    let (maindep_g, maindep_s) = rocket_param!(main_deploy_altitude_m);
    let (abcda_g, abcda_s) = rocket_param!(airbrake_max_cda_m2);
    let (abtarget_g, abtarget_s) = rocket_param!(target_apogee_m);

    let (elev_g, elev_s) = env_param!(elevation_m);
    let (temp_g, temp_s) = env_param!(temperature_c);
    let (hum_g, hum_s) = env_param!(humidity_pct);
    let (wind_g, wind_s) = env_param!(wind_mps);

    vec![
        ParamSpec { label: "Dry mass", unit: "kg", step: 0.01, min: 0.05, max: 50.0, get: dry_g, set: dry_s },
        ParamSpec { label: "Propellant mass", unit: "kg", step: 0.005, min: 0.0, max: 20.0, get: prop_g, set: prop_s },
        ParamSpec { label: "Total impulse", unit: "N\u{b7}s", step: 5.0, min: 1.0, max: 40960.0, get: imp_g, set: imp_s },
        ParamSpec { label: "Burn time", unit: "s", step: 0.1, min: 0.1, max: 30.0, get: burn_g, set: burn_s },
        ParamSpec { label: "Diameter", unit: "mm", step: 1.0, min: 5.0, max: 500.0, get: dia_g, set: dia_s },
        ParamSpec { label: "Drag coefficient (Cd)", unit: "", step: 0.01, min: 0.1, max: 1.5, get: cd_g, set: cd_s },
        ParamSpec { label: "Drogue descent rate", unit: "m/s", step: 0.5, min: 3.0, max: 40.0, get: drogue_g, set: drogue_s },
        ParamSpec { label: "Main descent rate", unit: "m/s", step: 0.5, min: 2.0, max: 20.0, get: main_g, set: main_s },
        ParamSpec { label: "Main deploy altitude", unit: "m AGL", step: 10.0, min: 10.0, max: 2000.0, get: maindep_g, set: maindep_s },
        ParamSpec { label: "Airbrake max Cd\u{b7}A", unit: "m\u{b2}", step: 0.001, min: 0.0, max: 0.05, get: abcda_g, set: abcda_s },
        ParamSpec { label: "Airbrake target apogee", unit: "m (0=off)", step: 10.0, min: 0.0, max: 5000.0, get: abtarget_g, set: abtarget_s },
        ParamSpec { label: "Launch elevation", unit: "m ASL", step: 25.0, min: 0.0, max: 5000.0, get: elev_g, set: elev_s },
        ParamSpec { label: "Temperature", unit: "\u{b0}C", step: 1.0, min: -40.0, max: 50.0, get: temp_g, set: temp_s },
        ParamSpec { label: "Humidity", unit: "%", step: 5.0, min: 0.0, max: 100.0, get: hum_g, set: hum_s },
        ParamSpec { label: "Wind speed", unit: "m/s", step: 0.5, min: 0.0, max: 30.0, get: wind_g, set: wind_s },
    ]
}

impl App {
    pub fn new() -> Self {
        let rocket = Rocket::default();
        let env = Environment::default();
        let result = physics::simulate(&rocket, &env);
        Self {
            rocket,
            env,
            selected: 0,
            result,
            should_quit: false,
        }
    }

    pub fn resimulate(&mut self) {
        self.result = physics::simulate(&self.rocket, &self.env);
    }

    pub fn adjust_selected(&mut self, specs: &[ParamSpec], direction: f64) {
        let spec = &specs[self.selected];
        let current = (spec.get)(self);
        let next = (current + direction * spec.step).clamp(spec.min, spec.max);
        (spec.set)(self, next);
        self.resimulate();
    }

    pub fn reset_defaults(&mut self) {
        self.rocket = Rocket::default();
        self.env = Environment::default();
        self.resimulate();
    }
}
