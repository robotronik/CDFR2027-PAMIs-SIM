use eframe::egui::{Frame, Id, Panel, Ui};
use egui_material3::{NavigationItem, NavigationRail};

const WIDTH: f32 = 96.0;
const SALT: &str = "rail";
const TABS: [(Tab, &str, &str); 4] = [
    (Tab::Table, "map", "Table"),
    (Tab::Match, "trophy", "Match"),
    (Tab::Pathfinding, "route", "Pathfinding"),
    (Tab::Control, "tune", "Control loop"),
];
const NO_TAB: usize = usize::MAX;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tab {
    Table,
    Match,
    Pathfinding,
    Control,
}

// A click on the open tab closes it
pub fn rail(ui: &mut Ui, open_tab: &mut Option<Tab>) {
    let panel = Panel::left(SALT).exact_size(WIDTH).resizable(false).frame(Frame::new());
    panel.show(ui, |ui| {
        let open = TABS.iter().position(|(tab, ..)| Some(*tab) == *open_tab);
        let mut selected = open.unwrap_or(NO_TAB);
        // The rail itself ignores that click
        let open_item = Id::unique(SALT).with(("navigation_rail_item", false, selected));
        let is_closing = ui.ctx().read_response(open_item).is_some_and(|item| item.clicked());
        let items = TABS.map(|(_, icon, label)| NavigationItem::new(icon, label));
        let rail = NavigationRail::new(&mut selected).id_salt(SALT);
        if ui.add(items.into_iter().fold(rail, NavigationRail::item)).changed() {
            *open_tab = Some(TABS[selected].0);
        } else if is_closing {
            *open_tab = None;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ui::theme;
    use eframe::egui::{Context, Event, Modifiers, PointerButton, RawInput, pos2};

    #[test]
    fn a_click_on_the_open_tab_closes_it() {
        let first_tab = pos2(48.0, 66.0);
        let ctx = Context::default();
        theme::install(&ctx);
        let mut open_tab = Some(Tab::Table);
        let mut click = || {
            for pressed in [true, false] {
                let (button, modifiers) = (PointerButton::Primary, Modifiers::NONE);
                let press = Event::PointerButton { pos: first_tab, button, pressed, modifiers };
                let events = vec![Event::PointerMoved(first_tab), press];
                let input = RawInput { events, ..Default::default() };
                ctx.run_ui(input, |ui| rail(ui, &mut open_tab)).textures_delta.clear();
            }
            open_tab
        };
        // Lays the rail out first
        assert_eq!(click(), Some(Tab::Table));
        assert_eq!(click(), None);
        assert_eq!(click(), Some(Tab::Table));
    }
}
