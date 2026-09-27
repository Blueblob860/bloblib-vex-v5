use std::fmt::Display;

use vexide::{color::Color, time::LowResolutionTime};

pub enum DiagType {
    DeviceMotor,
    DeviceDistance,
    DeviceRotation,
    Controller,
    Pid,
    Custom(usize),
}

pub struct DiagEntry {
    pub name: String,
    pub diag_type: DiagType,
    pub last_update: Option<LowResolutionTime>,
    pub max_update_rate: u128 = 10,
    pub data_entries: Vec<(String, Option<Color>)> = Vec::new(),
    pub data: Vec<Box<dyn Display>> = Vec::new(),
    pub quick_view_entries: Vec<usize> = Vec::new(),
    pub fg_color: Color = Color::new(255, 255, 255),
    pub bg_color: Color = Color::new(0, 0, 0),
}

impl DiagEntry {
    pub fn publish_data(&mut self, connected: bool, data: Vec<Box<dyn Display>>) {
        if connected {
            if let Some(update) = self.last_update
                && update.elapsed().as_millis() < self.max_update_rate { return; }
            self.last_update = Some(LowResolutionTime::now());
            self.data = data;
        } else {
            self.last_update = None;
            self.data.clear();
        }
    }
}