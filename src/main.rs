mod app;
mod flight_state;
mod physics;
mod ui;

use std::io;
use std::time::Duration;

use crossterm::{
    event::{self, Event, KeyCode, KeyEventKind, KeyModifiers},
    execute,
    terminal::{disable_raw_mode, enable_raw_mode, EnterAlternateScreen, LeaveAlternateScreen},
};
use ratatui::{backend::CrosstermBackend, Terminal};

use app::{params, App};

fn main() -> io::Result<()> {
    enable_raw_mode()?;
    let mut stdout = io::stdout();
    execute!(stdout, EnterAlternateScreen)?;
    let backend = CrosstermBackend::new(stdout);
    let mut terminal = Terminal::new(backend)?;

    let result = run(&mut terminal);

    disable_raw_mode()?;
    execute!(terminal.backend_mut(), LeaveAlternateScreen)?;
    terminal.show_cursor()?;

    result
}

fn run(terminal: &mut Terminal<CrosstermBackend<io::Stdout>>) -> io::Result<()> {
    let mut app = App::new();
    let specs = params();
    let param_count = specs.len();

    loop {
        terminal.draw(|frame| ui::draw(frame, &app))?;

        if event::poll(Duration::from_millis(200))? {
            if let Event::Key(key) = event::read()? {
                if key.kind != KeyEventKind::Press {
                    continue;
                }
                let fast = key.modifiers.contains(KeyModifiers::SHIFT);
                match key.code {
                    KeyCode::Char('q') | KeyCode::Esc => app.should_quit = true,
                    KeyCode::Up => {
                        app.selected = (app.selected + param_count - 1) % param_count;
                    }
                    KeyCode::Down => {
                        app.selected = (app.selected + 1) % param_count;
                    }
                    KeyCode::Left => {
                        let dir = if fast { -10.0 } else { -1.0 };
                        app.adjust_selected(&specs, dir);
                    }
                    KeyCode::Right => {
                        let dir = if fast { 10.0 } else { 1.0 };
                        app.adjust_selected(&specs, dir);
                    }
                    KeyCode::Char('r') | KeyCode::Char('R') => app.reset_defaults(),
                    _ => {}
                }
            }
        }

        if app.should_quit {
            break;
        }
    }

    Ok(())
}

#[cfg(test)]
mod smoke {
    use crate::physics::{simulate, Environment, Rocket};

    #[test]
    fn default_profile_is_sane() {
        let r = simulate(&Rocket::default(), &Environment::default());
        assert!(r.apogee_m > 50.0 && r.apogee_m < 2000.0);
        assert!(r.total_flight_time_s > 5.0 && r.total_flight_time_s < 200.0);
        // Lands under main chute, not in free-fall.
        assert!((r.landing_velocity_mps - Rocket::default().main_descent_mps).abs() < 0.5);
    }
}

#[cfg(test)]
mod airbrake_smoke {
    use crate::physics::{simulate, Environment, Rocket};

    #[test]
    fn controller_holds_target_apogee() {
        let mut rocket = Rocket::default();
        rocket.airbrake_max_cda_m2 = 0.003; // ~3x the body's own Cd*A, realistic for paddle brakes
        rocket.target_apogee_m = 350.0; // natural apogee is ~440m
        let r = simulate(&rocket, &Environment::default());
        println!("apogee={:.1} max_airbrake_pct={:.1}", r.apogee_m, r.max_airbrake_pct);
        assert!((r.apogee_m - 350.0).abs() < 30.0, "apogee {} not near target", r.apogee_m);
        assert!(r.max_airbrake_pct > 0.0);
    }

    #[test]
    fn disabled_when_target_zero() {
        let mut rocket = Rocket::default();
        rocket.airbrake_max_cda_m2 = 0.01;
        rocket.target_apogee_m = 0.0;
        let r = simulate(&rocket, &Environment::default());
        let baseline = simulate(&Rocket::default(), &Environment::default());
        assert!((r.apogee_m - baseline.apogee_m).abs() < 0.01);
        assert_eq!(r.max_airbrake_pct, 0.0);
    }
}
