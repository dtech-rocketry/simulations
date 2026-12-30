use ratatui::{
    layout::{Constraint, Direction, Layout, Rect},
    style::{Color, Modifier, Style},
    symbols,
    text::{Line, Span},
    widgets::{
        Axis, Block, Borders, Cell, Chart, Dataset, GraphType, List, ListItem, Paragraph, Row, Table,
    },
    Frame,
};

use crate::app::{params, App};
use crate::physics::Phase;

pub fn draw(frame: &mut Frame, app: &App) {
    let root = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Length(1), Constraint::Min(0), Constraint::Length(1)])
        .split(frame.area());

    draw_title(frame, root[0]);

    let body = Layout::default()
        .direction(Direction::Horizontal)
        .constraints([Constraint::Percentage(38), Constraint::Percentage(62)])
        .split(root[1]);

    draw_params(frame, body[0], app);

    let right = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Length(13), Constraint::Length(8), Constraint::Min(0)])
        .split(body[1]);

    draw_results(frame, right[0], app);
    draw_fc_log(frame, right[1], app);
    draw_chart(frame, right[2], app);

    draw_footer(frame, root[2]);
}

fn draw_title(frame: &mut Frame, area: Rect) {
    let title = Line::from(vec![
        Span::styled(" FLIGHT-SIM ", Style::default().fg(Color::Black).bg(Color::Cyan).add_modifier(Modifier::BOLD)),
        Span::raw("  rocket + environment \u{2192} TOF / apogee predictor  "),
        Span::styled("(flight-computer-2026-27)", Style::default().fg(Color::DarkGray)),
    ]);
    frame.render_widget(Paragraph::new(title), area);
}

fn draw_params(frame: &mut Frame, area: Rect, app: &App) {
    let specs = params();
    let items: Vec<ListItem> = specs
        .iter()
        .enumerate()
        .map(|(i, spec)| {
            let value = (spec.get)(app);
            let line = format!("{:<24} {:>9.2} {}", spec.label, value, spec.unit);
            let style = if i == app.selected {
                Style::default().fg(Color::Black).bg(Color::Yellow).add_modifier(Modifier::BOLD)
            } else {
                Style::default().fg(Color::White)
            };
            ListItem::new(Line::from(Span::styled(line, style)))
        })
        .collect();

    let section = |idx: usize| {
        if idx < 9 {
            "ROCKET"
        } else if idx < 11 {
            "AIRBRAKES"
        } else {
            "ENVIRONMENT"
        }
    };
    let mut rendered = Vec::new();
    let mut last_section = "";
    for (i, item) in items.into_iter().enumerate() {
        let s = section(i);
        if s != last_section {
            rendered.push(ListItem::new(Line::from(Span::styled(
                format!("-- {s} --"),
                Style::default().fg(Color::Cyan).add_modifier(Modifier::BOLD),
            ))));
            last_section = s;
        }
        rendered.push(item);
    }

    let list = List::new(rendered).block(
        Block::default()
            .title(" Parameters  (\u{2191}/\u{2193} select, \u{2190}/\u{2192} adjust, r reset) ")
            .borders(Borders::ALL)
            .border_style(Style::default().fg(Color::DarkGray)),
    );
    frame.render_widget(list, area);
}

fn draw_results(frame: &mut Frame, area: Rect, app: &App) {
    let r = &app.result;
    let rows = vec![
        Row::new(vec![
            Cell::from("Apogee"),
            Cell::from(format!("{:.1} m  ({:.0} ft)", r.apogee_m, r.apogee_m * 3.28084)),
        ]),
        Row::new(vec![Cell::from("Time to apogee"), Cell::from(format!("{:.2} s", r.time_to_apogee_s))]),
        Row::new(vec![
            Cell::from("Burnout velocity"),
            Cell::from(format!("{:.1} m/s  (Mach {:.2})", r.burnout_velocity_mps, r.burnout_velocity_mps / 343.0)),
        ]),
        Row::new(vec![Cell::from("Max velocity"), Cell::from(format!("{:.1} m/s", r.max_velocity_mps))]),
        Row::new(vec![Cell::from("Max acceleration"), Cell::from(format!("{:.1} g", r.max_accel_g))]),
        Row::new(vec![Cell::from("Landing velocity"), Cell::from(format!("{:.1} m/s", r.landing_velocity_mps))]),
        Row::new(vec![
            Cell::from("Airbrake peak deployment"),
            Cell::from(if app.rocket.airbrake_max_cda_m2 > 0.0 && app.rocket.target_apogee_m > 0.0 {
                format!("{:.0}%  (target {:.0} m)", r.max_airbrake_pct, app.rocket.target_apogee_m)
            } else {
                "disabled".to_string()
            }),
        ]),
        Row::new(vec![
            Cell::from("Total time of flight"),
            Cell::from(Span::styled(
                format!("{:.2} s", r.total_flight_time_s),
                Style::default().add_modifier(Modifier::BOLD).fg(Color::Green),
            )),
        ]),
    ];

    let table = Table::new(rows, [Constraint::Length(20), Constraint::Min(10)]).block(
        Block::default()
            .title(" Predicted Flight ")
            .borders(Borders::ALL)
            .border_style(Style::default().fg(Color::DarkGray)),
    );
    frame.render_widget(table, area);
}

fn draw_fc_log(frame: &mut Frame, area: Rect, app: &App) {
    let items: Vec<ListItem> = app
        .result
        .fc_state_times
        .iter()
        .map(|(label, t)| {
            ListItem::new(Line::from(vec![
                Span::styled(format!("{label:<8}"), Style::default().fg(Color::Magenta).add_modifier(Modifier::BOLD)),
                Span::raw(format!("t = {t:.2} s")),
            ]))
        })
        .collect();

    let items = if items.is_empty() {
        vec![ListItem::new(Line::from(Span::styled(
            "firmware never left ARMED for this profile",
            Style::default().fg(Color::DarkGray),
        )))]
    } else {
        items
    };

    let list = List::new(items).block(
        Block::default()
            .title(format!(
                " flight-computer-2026-27 state transitions   (burnout alt {:.0} m) ",
                app.result.burnout_altitude_m
            ))
            .borders(Borders::ALL)
            .border_style(Style::default().fg(Color::DarkGray)),
    );
    frame.render_widget(list, area);
}

fn draw_chart(frame: &mut Frame, area: Rect, app: &App) {
    let samples = &app.result.samples;
    if samples.is_empty() {
        frame.render_widget(Block::default().borders(Borders::ALL).title(" Altitude vs Time "), area);
        return;
    }

    let data: Vec<(f64, f64)> = samples.iter().map(|s| (s.t_s, s.altitude_m)).collect();
    let max_t = samples.last().map(|s| s.t_s).unwrap_or(1.0).max(1.0);
    let max_alt = app.result.apogee_m.max(1.0);

    let apogee_t = app.result.time_to_apogee_s;
    let marker = vec![(apogee_t, max_alt)];

    let fc_phase_label = samples.last().map(|s| s.phase).unwrap_or(Phase::Boost).label();

    let datasets = vec![
        Dataset::default()
            .name("altitude")
            .marker(symbols::Marker::Braille)
            .graph_type(GraphType::Line)
            .style(Style::default().fg(Color::Cyan))
            .data(&data),
        Dataset::default()
            .name("apogee")
            .marker(symbols::Marker::Dot)
            .graph_type(GraphType::Scatter)
            .style(Style::default().fg(Color::Yellow))
            .data(&marker),
    ];

    let chart = Chart::new(datasets)
        .block(
            Block::default()
                .title(format!(" Altitude vs Time   [last sim phase: {fc_phase_label}] "))
                .borders(Borders::ALL)
                .border_style(Style::default().fg(Color::DarkGray)),
        )
        .x_axis(
            Axis::default()
                .title("time (s)")
                .style(Style::default().fg(Color::DarkGray))
                .bounds([0.0, max_t])
                .labels(vec![
                    "0".to_string(),
                    format!("{:.0}", max_t / 2.0),
                    format!("{:.0}", max_t),
                ]),
        )
        .y_axis(
            Axis::default()
                .title("alt (m)")
                .style(Style::default().fg(Color::DarkGray))
                .bounds([0.0, max_alt * 1.1])
                .labels(vec![
                    "0".to_string(),
                    format!("{:.0}", max_alt / 2.0),
                    format!("{:.0}", max_alt),
                ]),
        );

    frame.render_widget(chart, area);
}

fn draw_footer(frame: &mut Frame, area: Rect) {
    let line = Line::from(vec![
        Span::styled(" q ", Style::default().fg(Color::Black).bg(Color::Red)),
        Span::raw(" quit   "),
        Span::styled(" \u{2191}\u{2193} ", Style::default().fg(Color::Black).bg(Color::Yellow)),
        Span::raw(" select param   "),
        Span::styled(" \u{2190}\u{2192} ", Style::default().fg(Color::Black).bg(Color::Yellow)),
        Span::raw(" adjust value (shift = x10)   "),
        Span::styled(" r ", Style::default().fg(Color::Black).bg(Color::Yellow)),
        Span::raw(" reset to defaults "),
    ]);
    frame.render_widget(Paragraph::new(line), area);
}
