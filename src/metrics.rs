// How well each axis went to its target, graded for the display

use crate::firmware::control_law::FULL_DUTY;
use crate::firmware::robot_state::{RobotPose, wrap_angle};
use crate::simulation::{Sample, Simulation};

// Colour thresholds, lower is better: (green up to, yellow up to), red above
const RISE_TIME_S: (f32, f32) = (1.0, 2.0);
const SETTLING_TIME_S: (f32, f32) = (1.0, 2.0);
const OVERSHOOT_PCT: (f32, f32) = (5.0, 20.0);
// In multiples of the settling band
const STEADY_STATE_BANDS: (f32, f32) = (1.0, 5.0);
const SIGN_CHANGES: (f32, f32) = (2.0, 6.0);
pub const SATURATION_PCT: (f32, f32) = (20.0, 50.0);

// Metrics table columns after the axis name
pub const COLUMNS: [&str; 6] = ["step", "rise", "settle", "overshoot", "ss error", "osc"];
pub const AXES: [(&str, &str); 3] = [("x", "mm"), ("y", "mm"), ("θ", "°")];

pub struct AxisMetrics {
    pub step: f32,
    // None when the step is ~zero, or the response never gets there
    pub rise_time: Option<f32>,
    pub overshoot_pct: Option<f32>,
    // None when the response is still outside the band at the end
    pub settling_time: Option<f32>,
    pub steady_state_error: f32,
    pub sign_changes: usize,
    pub band: f32,
}

// min_band: settling band floor, in the axis unit (2 mm, 1°)
fn analyze(times: &[f32], values: &[f32], start: f32, target: f32, min_band: f32) -> AxisMetrics {
    let step = target - start;
    let band = (0.02 * step.abs()).max(min_band);
    let has_step = step.abs() > min_band;
    let progress = |v: f32| (v - start) / step;
    let first_time_at =
        |fraction: f32| values.iter().position(|&v| progress(v) >= fraction).map(|i| times[i]);

    let rise_time = if has_step {
        first_time_at(0.1).zip(first_time_at(0.9)).map(|(t10, t90)| t90 - t10)
    } else {
        None
    };
    let overshoot_pct = has_step.then(|| {
        let peak = values.iter().map(|&v| progress(v)).fold(f32::MIN, f32::max);
        ((peak - 1.0) * 100.0).max(0.0)
    });

    let errors: Vec<f32> = values.iter().map(|v| target - v).collect();
    let settling_time = match errors.iter().rposition(|e| e.abs() > band) {
        None => Some(times[0]),
        Some(last) if last + 1 < times.len() => Some(times[last + 1]),
        Some(_) => None,
    };

    let window_start = times[times.len() - 1] - 0.5;
    let tail: Vec<f32> = times
        .iter()
        .zip(&errors)
        .filter(|(t, _)| **t >= window_start)
        .map(|(_, e)| e.abs())
        .collect();
    let steady_state_error = tail.iter().sum::<f32>() / tail.len() as f32;

    let signs: Vec<bool> = errors.iter().filter(|e| **e != 0.0).map(|e| *e > 0.0).collect();
    let sign_changes = signs.windows(2).filter(|w| w[0] != w[1]).count();

    AxisMetrics {
        step,
        rise_time,
        overshoot_pct,
        settling_time,
        steady_state_error,
        sign_changes,
        band,
    }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Grade {
    Good,
    Warn,
    Bad,
}

impl Grade {
    pub fn of(value: f32, (good, warn): (f32, f32)) -> Self {
        if value <= good {
            Grade::Good
        } else if value <= warn {
            Grade::Warn
        } else {
            Grade::Bad
        }
    }
}

fn verdict(m: &AxisMetrics) -> Grade {
    match m.settling_time {
        None => Grade::Bad,
        Some(t) if t > SETTLING_TIME_S.1 || m.overshoot_pct.unwrap_or(0.0) > OVERSHOOT_PCT.1 => {
            Grade::Warn
        }
        Some(_) => Grade::Good,
    }
}

pub fn verdict_text(grade: Grade) -> &'static str {
    match grade {
        Grade::Good => "SETTLED",
        Grade::Warn => "SLOW/OVERSHOOT",
        Grade::Bad => "NOT SETTLED",
    }
}

// Cells in COLUMNS order with their grade, and the axis verdict
pub fn metric_cells(unit: &str, m: &AxisMetrics) -> ([(String, Option<Grade>); 6], Grade) {
    let seconds = |t: Option<f32>, thresholds| match t {
        Some(t) => (format!("{t:.2} s"), Some(Grade::of(t, thresholds))),
        None => ("never".to_string(), Some(Grade::Bad)),
    };
    let dash = || ("—".to_string(), None);
    let rise = if m.overshoot_pct.is_some() { seconds(m.rise_time, RISE_TIME_S) } else { dash() };
    let overshoot = match m.overshoot_pct {
        Some(o) => (format!("{o:.1} %"), Some(Grade::of(o, OVERSHOOT_PCT))),
        None => dash(),
    };
    let cells = [
        (format!("{:.1} {unit}", m.step), None),
        rise,
        seconds(m.settling_time, SETTLING_TIME_S),
        overshoot,
        (
            format!("{:.2} {unit}", m.steady_state_error),
            Some(Grade::of(m.steady_state_error / m.band, STEADY_STATE_BANDS)),
        ),
        (m.sign_changes.to_string(), Some(Grade::of(m.sign_changes as f32, SIGN_CHANGES))),
    ];
    (cells, verdict(m))
}

// Unwrapped theta target, so the metrics follow the shortest rotation the controller takes
pub fn axis_metrics(simulation: &Simulation) -> [AxisMetrics; 3] {
    let samples = &simulation.samples;
    let (s, t) = (simulation.config().start, simulation.config().goal);
    let times: Vec<f32> = samples.iter().map(|s| s.t).collect();
    let series =
        |f: fn(&RobotPose) -> f32| samples.iter().map(|s| f(&s.measured)).collect::<Vec<_>>();
    let theta_target = s.theta + wrap_angle(t.theta - s.theta);
    [
        analyze(&times, &series(|p| p.x), s.x, t.x, 2.0),
        analyze(&times, &series(|p| p.y), s.y, t.y, 2.0),
        analyze(
            &times,
            &series(|p| p.theta.to_degrees()),
            s.theta.to_degrees(),
            theta_target.to_degrees(),
            1.0,
        ),
    ]
}

pub fn saturation_pct(samples: &[Sample]) -> f32 {
    let saturated =
        samples.iter().filter(|s| s.commands.iter().any(|c| c.unsigned_abs() >= FULL_DUTY)).count();
    100.0 * saturated as f32 / samples.len() as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(f: impl Fn(f32) -> f32) -> AxisMetrics {
        let times: Vec<f32> = (0..5000).map(|i| i as f32 * 1e-3).collect();
        let values: Vec<f32> = times.iter().map(|&t| f(t)).collect();
        analyze(&times, &values, 0.0, 100.0, 2.0)
    }

    #[test]
    fn first_order_step() {
        let tau = 0.3;
        let m = run(|t| 100.0 * (1.0 - (-t / tau).exp()));
        let rise = m.rise_time.unwrap();
        assert!((rise - 2.2 * tau).abs() < 0.01, "rise {rise}");
        assert_eq!(m.overshoot_pct, Some(0.0));
        assert!(m.settling_time.is_some());
        assert_eq!(m.sign_changes, 0);
    }

    #[test]
    fn overshooting_step() {
        let m = run(|t| 100.0 * (1.0 - (-t).exp() * (5.0 * t).cos()));
        assert!(m.overshoot_pct.unwrap() > 20.0);
        assert!(m.settling_time.is_some());
        assert!(m.sign_changes > 2);
    }

    #[test]
    fn oscillation_never_settles() {
        let m = run(|t| 100.0 + 50.0 * (10.0 * t).sin());
        assert!(m.settling_time.is_none());
    }
}
