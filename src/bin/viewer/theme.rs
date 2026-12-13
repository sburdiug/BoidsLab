use super::{BG, MINT, MUTED, PANEL, TEXT, locale::tr};
use macroquad::{
    prelude::*,
    ui::{Skin, root_ui},
};
use std::sync::OnceLock;

const TTF: &[u8] = include_bytes!("fonts/DejaVuSans.ttf");
const CONTROL: Color = Color::from_rgba(40, 54, 73, 255);
const HOVER: Color = Color::from_rgba(55, 73, 96, 255);
pub(super) const LINE: Color = Color::from_rgba(50, 67, 87, 255);

fn font() -> &'static Font {
    static FONT: OnceLock<Font> = OnceLock::new();
    FONT.get_or_init(|| load_ttf_font_from_bytes(TTF).expect("bundled DejaVu Sans"))
}

pub(crate) fn window_conf() -> Conf {
    Conf {
        window_title: "BoidsLab".into(),
        window_width: 1280,
        window_height: 760,
        window_resizable: true,
        ..Default::default()
    }
}

pub(super) fn label(text: &str, x: f32, y: f32, size: f32, color: Color) {
    let width = if x < PANEL {
        PANEL - x - 10.0
    } else {
        screen_width() - x - 6.0
    };
    fitted(text, x, y, size, width, color);
}

pub(super) fn text_width(text: &str, size: f32) -> f32 {
    measure_text(tr(text).as_ref(), Some(font()), (size * 2.) as u16, 0.5).width
}

pub(super) fn wrapped(text: &str, width: f32, size: f32) -> String {
    macroquad::text::wrap_text(&tr(text), Some(font()), (size * 2.) as u16, 0.5, width)
}

pub(super) fn fitted(text: &str, x: f32, y: f32, size: f32, width: f32, color: Color) {
    if width <= 0.0 || text.is_empty() {
        return;
    }
    let text = tr(text);
    // Sample glyphs at double resolution, including Ukrainian diacritics.
    let font_size = (size * 2.) as u16;
    let actual = measure_text(&text, Some(font()), font_size, 0.5).width;
    draw_text_ex(
        text.as_ref(),
        x.round(),
        y.round(),
        TextParams {
            font: Some(font()),
            font_size,
            font_scale: 0.5 * (width / actual.max(1.0)).min(1.0),
            color,
            ..Default::default()
        },
    );
}

pub(super) fn panel(rect: Rect, color: Color) {
    let Rect { x, y, w, h } = rect;
    let r = 5.0;
    draw_rectangle(x + r, y, w - 2.0 * r, h, color);
    draw_rectangle(x, y + r, w, h - 2.0 * r, color);
    for cx in [x + r, x + w - r] {
        for cy in [y + r, y + h - r] {
            draw_circle(cx, cy, r, color);
        }
    }
}

pub(super) fn centered(text: &str, rect: Rect, size: f32, color: Color) {
    let width = text_width(text, size).min(rect.w - 8.0);
    fitted(
        text,
        rect.x + (rect.w - width) * 0.5,
        rect.y + rect.h * 0.5 + size * 0.34,
        size,
        rect.w - 8.0,
        color,
    );
}

pub(super) fn tab(text: &str, x: f32, y: f32, width: f32, selected: bool) -> bool {
    let rect = Rect::new(x, y, width, 36.);
    let hovered = rect.contains(mouse_position().into());
    if selected || hovered {
        panel(
            rect,
            if selected {
                Color::from_rgba(24, 68, 71, 255)
            } else {
                CONTROL
            },
        );
    }
    if hovered {
        macroquad::miniquad::window::set_mouse_cursor(macroquad::miniquad::CursorIcon::Pointer);
    }
    centered(text, rect, 16., if selected { MINT } else { TEXT });
    hovered && is_mouse_button_pressed(MouseButton::Left)
}

pub(super) fn button(
    text: &str,
    x: f32,
    y: f32,
    width: f32,
    enabled: bool,
    selected: bool,
) -> bool {
    let rect = Rect::new(x, y, width, 36.0);
    let hovered = enabled && rect.contains(mouse_position().into());
    let (fill, ink) = if !enabled {
        (Color::from_rgba(29, 41, 58, 255), MUTED)
    } else if matches!(
        text,
        "Run [F5]" | "Pause [F5]" | "Run" | "Pause" | "Add [A]" | "Apply profile"
    ) {
        (
            if hovered {
                Color::from_rgba(135, 243, 212, 255)
            } else {
                MINT
            },
            BG,
        )
    } else if selected {
        (Color::from_rgba(22, 75, 76, 255), MINT)
    } else {
        (
            if hovered { HOVER } else { CONTROL },
            if text.starts_with("Delete") {
                super::DEAD
            } else {
                TEXT
            },
        )
    };
    panel(rect, fill);
    if enabled && !selected && !hovered && fill == CONTROL {
        draw_line(x + 5.0, y + 0.5, x + width - 5.0, y + 0.5, 1.0, LINE);
    }
    if selected && enabled {
        draw_rectangle(x + 7.0, y + 33.0, width - 14.0, 2.0, MINT);
    }
    centered(text, rect, 15.0, ink);
    if hovered {
        macroquad::miniquad::window::set_mouse_cursor(macroquad::miniquad::CursorIcon::Pointer);
    }
    hovered && is_mouse_button_pressed(MouseButton::Left)
}

pub(super) fn skin() -> Skin {
    let ui = root_ui();
    let editbox_style = ui
        .style_builder()
        .font(TTF)
        .expect("bundled DejaVu Sans")
        .font_size(16)
        .text_color(TEXT)
        .color(BG)
        .color_clicked(Color::from_rgba(31, 50, 71, 255))
        .color_selected(Color::from_rgba(50, 86, 121, 255))
        .build();
    Skin {
        editbox_style,
        ..ui.default_skin()
    }
}
