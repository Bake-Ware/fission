//! Text on pictures: a key of bodies and colors, and a sheet of several
//! shots with their names. Laid out by egui, drawn without a window.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Stroke};
use eframe::egui_wgpu;
use eframe::wgpu;

use crate::ui::theme;

/// RGBA8 rows.
pub struct Picture {
    pub size: [u32; 2],
    pub rgba: Vec<u8>,
}

impl Picture {
    fn filled(size: [u32; 2], color: Color32) -> Picture {
        Picture { size, rgba: color.to_array().repeat((size[0] * size[1]) as usize) }
    }

    /// Copy this over `onto` with its corner at `at`; what sticks out is lost.
    pub fn paste(&self, onto: &mut [u8], size: [u32; 2], at: [u32; 2]) {
        let width = self.size[0].min(size[0].saturating_sub(at[0])) as usize * 4;
        for y in 0..self.size[1].min(size[1].saturating_sub(at[1])) {
            let from = (y * self.size[0]) as usize * 4;
            let to = ((at[1] + y) * size[0] + at[0]) as usize * 4;
            onto[to..to + width].copy_from_slice(&self.rgba[from..from + width]);
        }
    }
}

/// Paint with egui into a picture of this size.
fn paint(device: &wgpu::Device, queue: &wgpu::Queue, size: [u32; 2], ground: Color32, draw: impl Fn(&egui::Painter)) -> Picture {
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let ctx = egui::Context::default();
    let screen = Rect::from_min_size(Pos2::ZERO, egui::vec2(size[0] as f32, size[1] as f32));
    let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
    let output = ctx.run_ui(input, |ui| draw(&ui.ctx().layer_painter(egui::LayerId::background())));
    let jobs = ctx.tessellate(output.shapes, 1.0);
    let descriptor = egui_wgpu::ScreenDescriptor { size_in_pixels: size, pixels_per_point: 1.0 };
    let options = egui_wgpu::RendererOptions { dithering: false, ..Default::default() };
    let mut renderer = egui_wgpu::Renderer::new(device, format, options);
    for (id, deltas) in &output.textures_delta.set {
        deltas.iter().for_each(|delta| renderer.update_texture(device, queue, *id, delta));
    }
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("text"),
        size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = texture.create_view(&Default::default());
    let mut encoder = device.create_command_encoder(&Default::default());
    let mut buffers = renderer.update_buffers(device, queue, &mut encoder, &jobs, &descriptor);
    {
        let [r, g, b, _] = ground.to_array().map(|c| c as f64 / 255.0);
        let pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("text"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &view,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a: 1.0 }), store: wgpu::StoreOp::Store },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        renderer.render(&mut pass.forget_lifetime(), &jobs, &descriptor);
    }
    buffers.push(encoder.finish());
    queue.submit(buffers);
    Picture { size, rgba: crate::viewport::read_pixels(device, queue, &texture) }
}

fn color(c: [f32; 3]) -> Color32 {
    let [r, g, b] = c.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
    Color32::from_rgb(r, g, b)
}

/// Names no wider than this many letters.
fn short(name: &str) -> String {
    if name.chars().count() <= 28 {
        name.to_string()
    } else {
        name.chars().take(27).chain(['…']).collect()
    }
}

/// How the key's rows fall into columns of `per` rows.
fn columns(count: usize, per: usize) -> usize {
    count.div_ceil(per.max(1)).max(1)
}

const ROW: f32 = 22.0;
/// More bodies than this aren't listed one by one.
const MOST: usize = 40;

/// A key: each body's color (and its cut face's, where that differs) and name.
pub fn legend(device: &wgpu::Device, queue: &wgpu::Queue, rows: &[(String, [f32; 3], [f32; 3])], scale: f32) -> Picture {
    let per = if rows.len() > 12 { 14 } else { 12 };
    key(device, queue, rows, per, scale.clamp(0.75, 3.0))
}

fn key(device: &wgpu::Device, queue: &wgpu::Queue, rows: &[(String, [f32; 3], [f32; 3])], per: usize, scale: f32) -> Picture {
    let p = theme::palette();
    let listed = &rows[..rows.len().min(MOST)];
    let mut names: Vec<String> = listed.iter().map(|r| short(&r.0)).collect();
    if rows.len() > MOST {
        names.push(format!("and {} more", rows.len() - MOST));
    }
    let row = ROW * scale;
    // Letters average a little over half the font's size.
    let longest = names.iter().map(|n| n.chars().count()).max().unwrap_or(0) as f32;
    let column = (longest * 8.2 + 44.0) * scale;
    let count = columns(names.len(), per);
    let lines = names.len().min(per);
    let size = [(count as f32 * column + 10.0 * scale) as u32, (lines as f32 * row + 12.0 * scale) as u32];
    paint(device, queue, size, p.surface, |painter| {
        for (i, name) in names.iter().enumerate() {
            let at = Pos2::new(10.0 * scale + (i / per) as f32 * column, 6.0 * scale + (i % per) as f32 * row);
            if let Some((_, body, cap)) = listed.get(i) {
                let swatch = Rect::from_min_size(at + egui::vec2(0.0, 3.0 * scale), egui::vec2(22.0, 16.0) * scale);
                painter.rect_filled(swatch, 2.0 * scale, color(*body));
                if body != cap {
                    painter.rect_filled(Rect::from_min_max(Pos2::new(swatch.center().x, swatch.min.y), swatch.max), 0.0, color(*cap));
                }
                painter.rect_stroke(swatch, 2.0 * scale, Stroke::new(1.0, p.muted), egui::StrokeKind::Inside);
            }
            painter.text(at + egui::vec2(30.0 * scale, row / 2.0), Align2::LEFT_CENTER, name, FontId::proportional(14.0 * scale), p.text);
        }
    })
}

/// Shots in rows of `across`, each with its name, and a key under them.
pub fn contact(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    title: &str,
    shots: &[(String, Picture)],
    rows: &[(String, [f32; 3], [f32; 3])],
    across: usize,
) -> Picture {
    let p = theme::palette();
    let [w, h] = shots.first().map_or([1, 1], |s| s.1.size);
    let gap = 8;
    let head = 40;
    let across = across.clamp(1, shots.len().max(1)) as u32;
    let down = (shots.len() as u32).div_ceil(across);
    let width = across * (w + gap) + gap;
    // Names run along the bottom, as many to a line as fit.
    let longest = rows.iter().take(MOST).map(|r| short(&r.0).chars().count()).max().unwrap_or(0) as f32;
    let fit = ((width as f32 - 20.0) / (longest * 8.2 + 44.0)).floor().max(1.0) as usize;
    let names = rows.len().min(MOST + 1);
    let key = key(device, queue, rows, names.div_ceil(fit), 1.0);
    let height = head + down * (h + gap) + key.size[1] + gap;
    let mut sheet = Picture::filled([width, height], p.surface);
    let label = |text: &str, font: f32, ground: Color32, ink: Color32, size: [u32; 2]| {
        paint(device, queue, size, ground, |painter| {
            painter.text(Pos2::new(10.0, size[1] as f32 / 2.0), Align2::LEFT_CENTER, text, FontId::proportional(font), ink);
        })
    };
    let put = |sheet: &mut Picture, part: &Picture, at: [u32; 2]| part.paste(&mut sheet.rgba, sheet.size, at);
    put(&mut sheet, &label(title, 20.0, p.surface, p.text, [width, head]), [0, 0]);
    for (i, (name, shot)) in shots.iter().enumerate() {
        let i = i as u32;
        let at = [gap + (i % across) * (w + gap), head + (i / across) * (h + gap)];
        put(&mut sheet, shot, at);
        let tag = [((name.chars().count() as f32 * 7.6) as u32 + 20).min(w), 26];
        put(&mut sheet, &label(name, 14.0, p.panel, p.text, tag), at);
    }
    put(&mut sheet, &key, [0, head + down * (h + gap)]);
    sheet
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pasting_stays_inside() {
        let mut onto = vec![0u8; 4 * 4 * 3];
        let red = Picture::filled([3, 3], Color32::RED);
        red.paste(&mut onto, [4, 3], [2, 1]);
        let lit: Vec<usize> = onto.chunks_exact(4).enumerate().filter(|(_, p)| p[0] == 255).map(|(i, _)| i).collect();
        assert_eq!(lit, vec![6, 7, 10, 11]);
        red.paste(&mut onto, [4, 3], [9, 9]);
    }

    #[test]
    fn long_names_are_cut_short() {
        assert_eq!(short("Lid"), "Lid");
        assert_eq!(short(&"x".repeat(60)).chars().count(), 28);
        assert_eq!((columns(12, 12), columns(13, 12), columns(0, 12)), (1, 2, 1));
    }
}
