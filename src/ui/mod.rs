pub mod diagnostics;
pub mod selector;

use crate::ui::{diagnostics::DiagEntry, selector::AutoCategory};

pub struct UiParams<RobotType> {
    pub autos: Vec<AutoCategory<RobotType>>,
    pub selected_auto: (usize, usize),
    pub diag_entries: Vec<DiagEntry>
}

impl<RobotType> UiParams<RobotType> {
    pub async fn run_selected_auto(&self, robot: &mut RobotType) {
        (self.autos[self.selected_auto.0].autos[self.selected_auto.1].route_fn)(robot).await;
    }
}

pub trait Ui {
    fn draw_selector(&mut self);

    fn draw_diagnostics(&mut self);

    fn calibrate(&mut self);
}