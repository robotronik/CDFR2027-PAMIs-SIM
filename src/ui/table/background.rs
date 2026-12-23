// The two pictures under everything else: the playmat and the cost grid

use super::painter::{DARK, THIN_WIDTH, TablePainter};
use crate::firmware::TABLE;
use crate::ui::theme;
use eframe::egui::{
    Color32, ColorImage, Context, Pos2, Rect, Stroke, StrokeKind, TextureFilter, TextureHandle,
    TextureOptions, pos2,
};
use std::rc::Rc;

const ARTWORK: &[u8] = include_bytes!("../../../assets/table_2027.png");

const BLOCKED_ALPHA: f32 = 0.45;
const ALPHA_PER_COST: f32 = 0.1;
const MAX_COSTLY_ALPHA: f32 = 0.25;

// Textures are only sent to the graphics card when they change
#[derive(Default)]
pub struct Background {
    artwork: Option<TextureHandle>,
    // With the costs it was made from
    grid: Option<(Rc<[u8]>, TextureHandle)>,
}

impl Background {
    pub fn draw_artwork(&mut self, painter: &TablePainter) {
        let artwork = self.artwork.get_or_insert_with(|| load_artwork(painter.ctx()));
        draw_over_table(painter, artwork);
        let outline = Stroke::new(THIN_WIDTH, DARK);
        painter.rect_stroke(painter.view.table_rect(), 0.0, outline, StrokeKind::Outside);
    }

    pub fn draw_grid(&mut self, painter: &TablePainter, costs: &Rc<[u8]>) {
        let is_drawn = |(drawn, _): &(Rc<[u8]>, _)| Rc::ptr_eq(drawn, costs);
        let (_, texture) = match self.grid.take().filter(is_drawn) {
            Some(grid) => self.grid.insert(grid),
            None => self.grid.insert((costs.clone(), load_grid(painter.ctx(), costs))),
        };
        draw_over_table(painter, texture);
    }
}

fn draw_over_table(painter: &TablePainter, texture: &TextureHandle) {
    let whole = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
    painter.image(texture.id(), painter.view.table_rect(), whole, Color32::WHITE);
}

fn load_artwork(ctx: &Context) -> TextureHandle {
    let image = image::load_from_memory(ARTWORK).expect("the table artwork is a PNG").to_rgb8();
    let size = [image.width() as usize, image.height() as usize];
    let options = TextureOptions::LINEAR.with_mipmap_mode(Some(TextureFilter::Linear));
    ctx.load_texture("table", ColorImage::from_rgb(size, &image), options)
}

fn load_grid(ctx: &Context, costs: &[u8]) -> TextureHandle {
    let pixels = costs.iter().map(|&cost| cost_color(cost)).collect();
    let image = ColorImage::new([TABLE.columns, TABLE.lines], pixels);
    ctx.load_texture("grid", image, TextureOptions::NEAREST)
}

fn cost_color(cost: u8) -> Color32 {
    let alpha = if cost == 0 {
        return Color32::TRANSPARENT;
    } else if cost == TABLE.blocked {
        BLOCKED_ALPHA
    } else {
        (f32::from(cost) * ALPHA_PER_COST).min(MAX_COSTLY_ALPHA)
    };
    theme::BAD.gamma_multiply(alpha)
}
