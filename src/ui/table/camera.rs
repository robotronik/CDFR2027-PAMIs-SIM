use crate::firmware::TABLE;
use eframe::egui::{PointerButton, Pos2, Rect, Response, Ui, Vec2, pos2, vec2};

const MAX_ZOOM: f32 = 8.0;
// Points per mm, when the panel leaves no room for the table
const MIN_SCALE: f32 = 0.001;
const ZOOM_PER_SCROLL_POINT: f32 = 0.002;

// Table points are (x, y) in mm. Screen right is table y, screen down is table x
#[derive(Clone, Copy)]
pub struct View {
    pub center: Pos2,
    // Screen points per mm
    pub scale: f32,
}

impl View {
    pub fn to_screen(self, table: Pos2) -> Pos2 {
        self.center + vec2(table.y, table.x) * self.scale
    }

    pub fn to_table(self, screen: Pos2) -> Pos2 {
        let offset = (screen - self.center) / self.scale;
        pos2(offset.y, offset.x)
    }

    pub fn rect(self, center: Pos2, half_x: f32, half_y: f32) -> Rect {
        Rect::from_center_size(self.to_screen(center), 2.0 * vec2(half_y, half_x) * self.scale)
    }

    pub fn table_rect(self) -> Rect {
        self.rect(Pos2::ZERO, TABLE.half_width, TABLE.half_length)
    }
}

pub struct Camera {
    zoom: f32,
    // In screen points
    pan: Vec2,
}

impl Default for Camera {
    fn default() -> Self {
        Self { zoom: 1.0, pan: Vec2::ZERO }
    }
}

impl Camera {
    // The table fits in area at zoom 1
    pub fn view(&self, area: Rect) -> View {
        View { center: area.center() + self.pan, scale: fit_scale(area) * self.zoom }
    }

    // Wheel or pinch to zoom, middle button to pan
    pub fn follow_mouse(&mut self, ui: &Ui, response: &Response, area: Rect) {
        if response.dragged_by(PointerButton::Middle) {
            self.pan += response.drag_delta();
        }
        if let Some(pointer) = response.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            let factor = (scroll * ZOOM_PER_SCROLL_POINT).exp() * pinch;
            self.zoom_around(area, pointer, factor);
        }
        self.limit_pan(area);
    }

    // Keeps what is under the pointer where it is
    fn zoom_around(&mut self, area: Rect, pointer: Pos2, factor: f32) {
        let zoom = (self.zoom * factor).clamp(1.0, MAX_ZOOM);
        let center = area.center() + self.pan;
        self.pan = pointer + (center - pointer) * (zoom / self.zoom) - area.center();
        self.zoom = zoom;
    }

    // The table always covers what it covered at zoom 1
    fn limit_pan(&mut self, area: Rect) {
        let half = vec2(TABLE.half_length, TABLE.half_width) * fit_scale(area);
        let limit = half * (self.zoom - 1.0);
        self.pan = self.pan.clamp(-limit, limit);
    }
}

fn fit_scale(area: Rect) -> f32 {
    let along_y = area.width() / (2.0 * TABLE.half_length);
    let along_x = area.height() / (2.0 * TABLE.half_width);
    along_y.min(along_x).max(MIN_SCALE)
}

#[cfg(test)]
mod tests {
    use super::*;

    const VIEW: View = View { center: pos2(600.0, 400.0), scale: 0.3 };

    #[test]
    fn screen_and_table_points_round_trip() {
        let at = pos2(-300.0, 1200.0);
        assert!(VIEW.to_table(VIEW.to_screen(at)).distance(at) < 0.01);
    }

    #[test]
    fn the_blue_side_is_on_the_right() {
        assert!(VIEW.to_screen(pos2(0.0, 1000.0)).x > VIEW.center.x);
    }

    #[test]
    fn no_room_for_the_table_is_fine() {
        let area = Rect::from_min_max(pos2(100.0, 100.0), pos2(60.0, 500.0));
        let mut camera = Camera::default();
        camera.zoom_around(area, area.center(), 2.0);
        camera.limit_pan(area);
        assert!(camera.view(area).scale > 0.0);
    }
}
