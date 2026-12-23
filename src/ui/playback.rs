// Play, pause, speed and timeline

use super::widgets::{icon_button, labelled_value};
use crate::simulation::{Command, History, Snapshot, TICK_S};
use eframe::egui::{Context, Ui, vec2};
use egui_material3::{MaterialButton, MaterialIconButton, MaterialSlider};

const SPEEDS: [f32; 6] = [0.25, 0.5, 1.0, 2.0, 5.0, 10.0];
const NORMAL_SPEED: usize = 2;
// A slow frame doesn't make the simulation jump
const MAX_FRAME_S: f32 = 0.1;

const SPEED_BUTTON_WIDTH: f32 = 64.0;
// Everything but the timeline
const BUTTONS_WIDTH: f32 = 250.0;
const MAX_TIMELINE_WIDTH: f32 = 400.0;

pub struct Playback {
    is_playing: bool,
    speed: usize,
    // Time played, but shorter than a tick
    leftover_s: f32,
    // The time to look at. None: now
    past_s: Option<f32>,
}

impl Playback {
    pub fn new() -> Self {
        Self { is_playing: true, speed: NORMAL_SPEED, leftover_s: 0.0, past_s: None }
    }

    pub fn play(&mut self) {
        self.is_playing = true;
        self.past_s = None;
    }

    pub fn toggle(&mut self) {
        if self.is_playing {
            self.is_playing = false;
        } else {
            self.play();
        }
    }

    pub fn go_to_now(&mut self) {
        self.past_s = None;
    }

    pub fn is_playing(&self) -> bool {
        self.is_playing
    }

    // How far the simulation goes in this frame
    pub fn ticks_to_play(&mut self, ctx: &Context) -> usize {
        let frame_s = ctx.input(|i| i.stable_dt).min(MAX_FRAME_S);
        self.leftover_s += frame_s * SPEEDS[self.speed];
        let ticks = (self.leftover_s / TICK_S).floor();
        self.leftover_s -= ticks * TICK_S;
        ticks as usize
    }

    pub fn shown<'a>(&self, history: &'a History) -> &'a Snapshot {
        self.past_s.map_or(history.now(), |time_s| history.at(time_s))
    }

    pub fn show(&mut self, ui: &mut Ui, free_width: f32, now_s: f32) -> Option<Command> {
        let (icon, help) = if self.is_playing {
            ("pause", "Pause (space)")
        } else {
            ("play_arrow", "Play (space)")
        };
        if icon_button(ui, MaterialIconButton::filled(icon), help) {
            self.toggle();
        }
        let restart = icon_button(ui, MaterialIconButton::standard("replay"), "Start again from 0")
            .then_some(Command::Restart);
        let speed = MaterialButton::text(format!("{}x", SPEEDS[self.speed]))
            .min_size(vec2(SPEED_BUTTON_WIDTH, 0.0));
        if ui.add(speed).on_hover_text("Speed of the time").clicked() {
            self.speed = (self.speed + 1) % SPEEDS.len();
        }
        self.timeline(ui, (free_width - BUTTONS_WIDTH).min(MAX_TIMELINE_WIDTH), now_s);
        restart
    }

    fn timeline(&mut self, ui: &mut Ui, width: f32, now_s: f32) {
        let mut time_s = self.past_s.unwrap_or(now_s);
        let timeline = MaterialSlider::new(&mut time_s, 0.0..=now_s.max(TICK_S));
        if ui.add(timeline.show_value(false).width(width)).changed() {
            self.is_playing = false;
            self.past_s = (time_s < now_s).then_some(time_s);
        }
        labelled_value(ui, "seconds", format!("{time_s:.2}"));
    }
}
