use bytemuck::{Pod, Zeroable};
use eframe::egui_wgpu::RenderState;
use eframe::wgpu::{self, util::DeviceExt};
use fission_kernel::{Mesh, Plane};
use glam::{Mat4, Vec3};

use super::pick::pack_id;

const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const SAMPLES: u32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    ids: [u32; 16],
    /// x: how many bodies the body table holds.
    bodies: [u32; 4],
    clip: [f32; 4],
    // Background gradient top and bottom; theme.x is 1 in dark mode.
    bg_top: [f32; 4],
    bg_bottom: [f32; 4],
    theme: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct FaceVertex {
    pos: [f32; 3],
    normal: [f32; 3],
    id: u32,
    /// The face's own colour (alpha 0: none), under its body's appearance.
    color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct LineVertex {
    pub pos: [f32; 3],
    pub color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CanvasVertex {
    pos: [f32; 3],
    uv: [f32; 2],
    opacity: f32,
}

/// A reference image to draw: its decoded pixels and where its corners go
/// (bottom-left, bottom-right, top-right, top-left) with their image coords.
pub struct CanvasDraw<'a> {
    /// Identifies the image, so it is uploaded once.
    pub key: &'a str,
    pub image: &'a CanvasImage,
    pub corners: [[f32; 3]; 4],
    pub uv: [[f32; 2]; 4],
    pub opacity: f32,
}

/// Decoded RGBA8 pixels.
pub struct CanvasImage {
    pub size: [u32; 2],
    pub rgba: Vec<u8>,
}

struct CanvasGpu {
    key: String,
    bind_group: wgpu::BindGroup,
    vertices: wgpu::Buffer,
}

pub struct Frame {
    pub view_proj: Mat4,
    pub eye: Vec3,
    pub hovered: u32,
    /// Face ids to highlight; only the first 15 are shown.
    pub selected: Vec<u32>,
    /// Bodies (by display index) to tint as selected.
    pub selected_bodies: Vec<u32>,
    /// Section plane (normal, d): cut away where normal·p > d.
    pub clip: Option<glam::Vec4>,
    /// Appearance per display body (alpha 0 = default gray).
    pub colors: Vec<[f32; 4]>,
}

/// Bodies per row of the body table.
const BODY_TABLE_WIDTH: usize = 256;
/// A face id keeps its body in 16 bits (see `pick::pack_id`), so this many
/// bodies can be told apart at all.
const MAX_BODIES: usize = 0xFFFE;

/// The body table's texels, in whole rows: rgb is the body's color, and
/// alpha says whether it has one (1) and whether it's selected (2).
fn body_texels(colors: &[[f32; 4]], selected: &[u32]) -> Vec<[f32; 4]> {
    let count = colors.len().max(selected.iter().map(|&b| b as usize + 1).max().unwrap_or(0)).min(MAX_BODIES);
    let mut texels = vec![[0.0f32; 4]; count.max(1).div_ceil(BODY_TABLE_WIDTH) * BODY_TABLE_WIDTH];
    for (texel, c) in texels.iter_mut().zip(colors) {
        if c[3] > 0.0 {
            *texel = [c[0], c[1], c[2], 1.0];
        }
    }
    for &b in selected {
        if let Some(texel) = texels.get_mut(b as usize) {
            texel[3] += 2.0;
        }
    }
    texels
}

/// A body table of `rows` rows, and the bind group that shows it to the shader.
fn body_table(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, globals: &wgpu::Buffer, rows: u32) -> (wgpu::Texture, wgpu::BindGroup) {
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("body table"),
        size: wgpu::Extent3d { width: BODY_TABLE_WIDTH as u32, height: rows.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba32Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("globals"),
        layout,
        entries: &[
            wgpu::BindGroupEntry { binding: 0, resource: globals.as_entire_binding() },
            wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&texture.create_view(&Default::default())) },
        ],
    });
    (texture, bind_group)
}

struct Targets {
    size: [u32; 2],
    msaa: wgpu::TextureView,
    depth: wgpu::TextureView,
    resolve: wgpu::TextureView,
    resolve_texture: wgpu::Texture,
}

struct Geometry {
    vertices: wgpu::Buffer,
    count: u32,
}

/// Renders the 3D scene into an offscreen texture that egui shows as an image.
/// Owning the target lets us pick MSAA and depth independently of the window.
pub struct ViewportRenderer {
    globals: wgpu::Buffer,
    layout: wgpu::BindGroupLayout,
    bind_group: wgpu::BindGroup,
    /// One texel per display body: its color and whether it's selected.
    /// A texture and not a storage buffer, which GL-class devices lack.
    body_table: wgpu::Texture,
    /// What the table holds, to skip uploads when nothing changed.
    body_texels: Vec<[f32; 4]>,
    background: wgpu::RenderPipeline,
    faces_pipeline: wgpu::RenderPipeline,
    lines_pipeline: wgpu::RenderPipeline,
    canvas_pipeline: wgpu::RenderPipeline,
    canvas_layout: wgpu::BindGroupLayout,
    canvas_sampler: wgpu::Sampler,
    /// Uploaded images by key; reused across frames.
    canvas_textures: Vec<(String, wgpu::TextureView)>,
    canvases: Vec<CanvasGpu>,
    targets: Option<Targets>,
    texture_id: Option<eframe::egui::TextureId>,
    faces: Option<Geometry>,
    edges: Option<Geometry>,
    grid: Option<Geometry>,
}

impl ViewportRenderer {
    pub fn new(device: &wgpu::Device) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("viewport"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: std::mem::size_of::<Globals>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: false },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
            ],
        });
        let (body_table, bind_group) = body_table(device, &layout, &globals, 1);
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("viewport"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });

        let pipeline = |label: &str,
                        vs: &str,
                        fs: &str,
                        buffers: &[Option<wgpu::VertexBufferLayout>],
                        topology: wgpu::PrimitiveTopology,
                        depth: wgpu::DepthStencilState,
                        blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some(vs),
                    compilation_options: Default::default(),
                    buffers,
                },
                primitive: wgpu::PrimitiveState { topology, cull_mode: None, ..Default::default() },
                depth_stencil: Some(depth),
                multisample: wgpu::MultisampleState { count: SAMPLES, ..Default::default() },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: COLOR_FORMAT,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };

        let depth = |write: bool, compare: wgpu::CompareFunction, bias: wgpu::DepthBiasState| wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(write),
            depth_compare: Some(compare),
            stencil: Default::default(),
            bias,
        };

        let background = pipeline(
            "background",
            "bg_vs",
            "bg_fs",
            &[],
            wgpu::PrimitiveTopology::TriangleList,
            depth(false, wgpu::CompareFunction::Always, Default::default()),
            None,
        );

        let face_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Uint32, 3 => Float32x4];
        let faces_pipeline = pipeline(
            "faces",
            "face_vs",
            "face_fs",
            &[Some(wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<FaceVertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &face_attrs,
            })],
            wgpu::PrimitiveTopology::TriangleList,
            // Push faces back slightly so their edges draw cleanly on top.
            depth(true, wgpu::CompareFunction::Less, wgpu::DepthBiasState { constant: 2, slope_scale: 1.5, clamp: 0.0 }),
            None,
        );

        let line_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4];
        let lines_pipeline = pipeline(
            "lines",
            "line_vs",
            "line_fs",
            &[Some(wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<LineVertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &line_attrs,
            })],
            wgpu::PrimitiveTopology::LineList,
            depth(false, wgpu::CompareFunction::LessEqual, Default::default()),
            Some(wgpu::BlendState::ALPHA_BLENDING),
        );

        // Canvases: their own layout, adding the image at group 1.
        let canvas_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("canvas"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let canvas_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("canvas"),
            bind_group_layouts: &[Some(&layout), Some(&canvas_layout)],
            immediate_size: 0,
        });
        let canvas_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x2, 2 => Float32];
        let canvas_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("canvas"),
            layout: Some(&canvas_pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("canvas_vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<CanvasVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &canvas_attrs,
                })],
            },
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            // Hidden by bodies in front, but doesn't hide them: they show through.
            depth_stencil: Some(depth(false, wgpu::CompareFunction::LessEqual, Default::default())),
            multisample: wgpu::MultisampleState { count: SAMPLES, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("canvas_fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: COLOR_FORMAT,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });
        let canvas_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("canvas"),
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });

        let mut renderer = ViewportRenderer {
            globals,
            layout,
            bind_group,
            body_table,
            body_texels: Vec::new(),
            background,
            faces_pipeline,
            lines_pipeline,
            canvas_pipeline,
            canvas_layout,
            canvas_sampler,
            canvas_textures: Vec::new(),
            canvases: Vec::new(),
            targets: None,
            texture_id: None,
            faces: None,
            edges: None,
            grid: None,
        };
        renderer.grid = line_geometry(device, &grid_lines(&Plane::XY, 10.0, 25));
        renderer
    }

    /// Rebuild the grid on `plane` with `spacing` between lines.
    pub fn set_grid(&mut self, device: &wgpu::Device, plane: &Plane, spacing: f64, half_cells: i32) {
        self.grid = line_geometry(device, &grid_lines(plane, spacing, half_cells));
    }

    /// Draw no grid (for stills).
    pub fn hide_grid(&mut self) {
        self.grid = None;
    }

    /// Upload the bodies' meshes. Call when the document regenerates or a
    /// joint moves bodies.
    pub fn set_meshes<'a>(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        meshes: impl IntoIterator<Item = (usize, &'a Mesh)>,
    ) {
        let mut vertices = Vec::new();
        let mut edges = Vec::new();
        let edge_color = [0.12, 0.14, 0.17, 1.0];

        for (body, mesh) in meshes {
            // Unshare vertices per triangle so each one carries its face id.
            for (t, tri) in mesh.indices.chunks_exact(3).enumerate() {
                let id = pack_id(body, mesh.face_ids[t]);
                let color = super::appearance(mesh.face_colors.get(mesh.face_ids[t] as usize).copied().flatten());
                for &i in tri {
                    vertices.push(FaceVertex {
                        pos: mesh.positions[i as usize],
                        normal: mesh.normals.get(i as usize).copied().unwrap_or([0.0, 0.0, 1.0]),
                        id,
                        color,
                    });
                }
            }
            for polyline in &mesh.edges {
                for pair in polyline.windows(2) {
                    edges.push(LineVertex { pos: pair[0], color: edge_color });
                    edges.push(LineVertex { pos: pair[1], color: edge_color });
                }
            }
        }

        self.faces = upload(device, queue, self.faces.take(), "faces", &vertices);
        self.edges = upload(device, queue, self.edges.take(), "edges", &edges);
    }

    /// Set the reference images to draw. Images are uploaded the first time
    /// their key is seen.
    pub fn set_canvases(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, canvases: &[CanvasDraw]) {
        self.canvases.clear();
        for c in canvases {
            if !self.canvas_textures.iter().any(|(k, _)| k == c.key) {
                let [w, h] = c.image.size;
                let extent = wgpu::Extent3d { width: w.max(1), height: h.max(1), depth_or_array_layers: 1 };
                let texture = device.create_texture(&wgpu::TextureDescriptor {
                    label: Some("canvas image"),
                    size: extent,
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: wgpu::TextureFormat::Rgba8UnormSrgb,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
                    view_formats: &[],
                });
                queue.write_texture(
                    texture.as_image_copy(),
                    &c.image.rgba,
                    wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * w), rows_per_image: Some(h) },
                    extent,
                );
                self.canvas_textures.push((c.key.to_string(), texture.create_view(&Default::default())));
            }
            let view = &self.canvas_textures.iter().find(|(k, _)| k == c.key).unwrap().1;
            let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("canvas"),
                layout: &self.canvas_layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(view) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::Sampler(&self.canvas_sampler) },
                ],
            });
            let v = |i: usize| CanvasVertex { pos: c.corners[i], uv: c.uv[i], opacity: c.opacity };
            let quad = [v(0), v(1), v(2), v(0), v(2), v(3)];
            let vertices = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("canvas"),
                contents: bytemuck::cast_slice(&quad),
                usage: wgpu::BufferUsages::VERTEX,
            });
            self.canvases.push(CanvasGpu { key: c.key.to_string(), bind_group, vertices });
        }
        // Forget images no canvas uses any more.
        let used: Vec<&str> = self.canvases.iter().map(|c| c.key.as_str()).collect();
        self.canvas_textures.retain(|(k, _)| used.contains(&k.as_str()));
    }

    /// Render a frame at `size` physical pixels and return the egui texture showing it.
    pub fn render(&mut self, rs: &RenderState, size: [u32; 2], frame: &Frame) -> eframe::egui::TextureId {
        let size = [size[0].max(1), size[1].max(1)];
        if self.ensure_targets(&rs.device, size) || self.texture_id.is_none() {
            self.register_texture(rs);
        }
        self.draw(&rs.device, &rs.queue, frame);
        self.texture_id.expect("texture registered above")
    }

    /// Render a frame at `size` pixels and read it back as RGBA8 rows (for
    /// headless export).
    pub fn render_pixels(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, size: [u32; 2], frame: &Frame) -> Vec<u8> {
        let size = [size[0].max(1), size[1].max(1)];
        self.ensure_targets(device, size);
        self.draw(device, queue, frame);
        let targets = self.targets.as_ref().unwrap();
        // Rows are copied padded to 256 bytes.
        let row = size[0] * 4;
        let padded = row.div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT) * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: (padded * size[1]) as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("readback") });
        encoder.copy_texture_to_buffer(
            targets.resolve_texture.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &buffer,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(padded), rows_per_image: None },
            },
            wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
        );
        queue.submit([encoder.finish()]);
        let slice = buffer.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = device.poll(wgpu::PollType::wait_indefinitely());
        let Ok(data) = slice.get_mapped_range() else { return Vec::new() };
        let mut out = Vec::with_capacity((row * size[1]) as usize);
        for y in 0..size[1] as usize {
            out.extend_from_slice(&data[y * padded as usize..][..row as usize]);
        }
        out
    }

    fn draw(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, frame: &Frame) {
        let texels = body_texels(&frame.colors, &frame.selected_bodies);
        let rows = (texels.len() / BODY_TABLE_WIDTH) as u32;
        if rows > self.body_table.height() {
            (self.body_table, self.bind_group) = body_table(device, &self.layout, &self.globals, rows);
            self.body_texels.clear();
        }
        if texels != self.body_texels {
            queue.write_texture(
                self.body_table.as_image_copy(),
                bytemuck::cast_slice(&texels),
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(BODY_TABLE_WIDTH as u32 * 16), rows_per_image: None },
                wgpu::Extent3d { width: BODY_TABLE_WIDTH as u32, height: rows, depth_or_array_layers: 1 },
            );
            self.body_texels = texels;
        }
        let targets = self.targets.as_ref().unwrap();

        let globals = Globals {
            view_proj: frame.view_proj.to_cols_array_2d(),
            eye: frame.eye.extend(1.0).to_array(),
            ids: {
                let mut ids = [0u32; 16];
                ids[0] = frame.hovered;
                for (slot, id) in ids[1..].iter_mut().zip(&frame.selected) {
                    *slot = *id;
                }
                ids
            },
            bodies: [self.body_texels.len() as u32, 0, 0, 0],
            clip: frame.clip.map_or([0.0; 4], |c| c.to_array()),
            bg_top: { let p = crate::ui::theme::palette(); [p.bg_top[0], p.bg_top[1], p.bg_top[2], 1.0] },
            bg_bottom: { let p = crate::ui::theme::palette(); [p.bg_bottom[0], p.bg_bottom[1], p.bg_bottom[2], 1.0] },
            theme: [if crate::ui::theme::is_dark() { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0],
        };
        queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&globals));

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("viewport") });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("viewport"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &targets.msaa,
                    depth_slice: None,
                    resolve_target: Some(&targets.resolve),
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                        store: wgpu::StoreOp::Discard,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &targets.depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_bind_group(0, &self.bind_group, &[]);

            pass.set_pipeline(&self.background);
            pass.draw(0..3, 0..1);

            if let Some(faces) = &self.faces {
                pass.set_pipeline(&self.faces_pipeline);
                pass.set_vertex_buffer(0, faces.vertices.slice(..));
                pass.draw(0..faces.count, 0..1);
            }

            pass.set_pipeline(&self.lines_pipeline);
            for lines in [&self.grid, &self.edges].into_iter().flatten() {
                pass.set_vertex_buffer(0, lines.vertices.slice(..));
                pass.draw(0..lines.count, 0..1);
            }

            // After everything opaque, so bodies behind show through.
            if !self.canvases.is_empty() {
                pass.set_pipeline(&self.canvas_pipeline);
                for c in &self.canvases {
                    pass.set_bind_group(1, &c.bind_group, &[]);
                    pass.set_vertex_buffer(0, c.vertices.slice(..));
                    pass.draw(0..6, 0..1);
                }
            }
        }
        queue.submit([encoder.finish()]);
    }

    /// (Re)make the render targets for `size`; true if they changed.
    fn ensure_targets(&mut self, device: &wgpu::Device, size: [u32; 2]) -> bool {
        if self.targets.as_ref().is_some_and(|t| t.size == size) {
            return false;
        }
        let raw_texture = |label, samples, format, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: samples,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
        };
        let texture = |label, samples, format, usage| {
            let t: wgpu::Texture = raw_texture(label, samples, format, usage);
            t.create_view(&Default::default())
        };
        let resolve_texture = raw_texture(
            "viewport color",
            1,
            COLOR_FORMAT,
            wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
        );
        self.targets = Some(Targets {
            size,
            msaa: texture("viewport msaa", SAMPLES, COLOR_FORMAT, wgpu::TextureUsages::RENDER_ATTACHMENT),
            depth: texture("viewport depth", SAMPLES, DEPTH_FORMAT, wgpu::TextureUsages::RENDER_ATTACHMENT),
            resolve: resolve_texture.create_view(&Default::default()),
            resolve_texture,
        });
        true
    }

    /// Show the current color target through egui.
    fn register_texture(&mut self, rs: &RenderState) {
        let targets = self.targets.as_ref().unwrap();
        let mut egui_renderer = rs.renderer.write();
        match self.texture_id {
            Some(id) => egui_renderer.update_egui_texture_from_wgpu_texture(&rs.device, &targets.resolve, wgpu::FilterMode::Linear, id),
            None => {
                self.texture_id =
                    Some(egui_renderer.register_native_texture(&rs.device, &targets.resolve, wgpu::FilterMode::Linear));
            }
        }
    }
}

fn line_geometry(device: &wgpu::Device, lines: &[LineVertex]) -> Option<Geometry> {
    (!lines.is_empty()).then(|| Geometry {
        vertices: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("lines"),
            contents: bytemuck::cast_slice(lines),
            usage: wgpu::BufferUsages::VERTEX,
        }),
        count: lines.len() as u32,
    })
}

/// `vertices` in `old`'s buffer when they fit, else in a new one. A joint
/// moving bodies re-uploads every frame, and allocating GPU buffers that
/// often made playback stutter.
fn upload<V: Pod>(device: &wgpu::Device, queue: &wgpu::Queue, old: Option<Geometry>, label: &str, vertices: &[V]) -> Option<Geometry> {
    if vertices.is_empty() {
        return None;
    }
    let bytes: &[u8] = bytemuck::cast_slice(vertices);
    let buffer = match old {
        Some(g) if g.vertices.size() >= bytes.len() as u64 => {
            queue.write_buffer(&g.vertices, 0, bytes);
            g.vertices
        }
        _ => device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some(label),
            contents: bytes,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        }),
    };
    Some(Geometry { vertices: buffer, count: vertices.len() as u32 })
}

/// Grid on `plane` with heavier lines every 5 cells and its axes colored
/// by the world axis they run along (X red, Y green, Z blue).
fn grid_lines(plane: &Plane, spacing: f64, half_cells: i32) -> Vec<LineVertex> {
    let extent = spacing * half_cells as f64;
    let (u, v) = (plane.x_dir, plane.y_dir());
    // Lift the grid a hair off the plane so it doesn't fight a face lying on it.
    let o: [f64; 3] = std::array::from_fn(|k| plane.origin[k] + plane.normal[k] * 0.01);
    let at = |a: f64, b: f64| -> [f32; 3] { std::array::from_fn(|k| (o[k] + u[k] * a + v[k] * b) as f32) };
    let minor = [0.35, 0.37, 0.42, 0.18];
    let major = [0.30, 0.32, 0.37, 0.35];
    let mut out = Vec::new();
    for i in -half_cells..=half_cells {
        if i == 0 {
            continue;
        }
        let color = if i % 5 == 0 { major } else { minor };
        let d = i as f64 * spacing;
        out.push(LineVertex { pos: at(d, -extent), color });
        out.push(LineVertex { pos: at(d, extent), color });
        out.push(LineVertex { pos: at(-extent, d), color });
        out.push(LineVertex { pos: at(extent, d), color });
    }
    let axis_color = |dir: [f64; 3]| -> [f32; 4] {
        let k = (0..3).max_by(|&a, &b| dir[a].abs().total_cmp(&dir[b].abs())).unwrap();
        [[0.85, 0.20, 0.20, 0.9], [0.20, 0.65, 0.25, 0.9], [0.20, 0.40, 0.85, 0.9]][k]
    };
    out.push(LineVertex { pos: at(-extent, 0.0), color: axis_color(u) });
    out.push(LineVertex { pos: at(extent, 0.0), color: axis_color(u) });
    out.push(LineVertex { pos: at(0.0, -extent), color: axis_color(v) });
    out.push(LineVertex { pos: at(0.0, extent), color: axis_color(v) });
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_body_keeps_its_color_and_selection() {
        // Nothing to show still makes one row.
        assert_eq!(body_texels(&[], &[]).len(), BODY_TABLE_WIDTH);
        // 300 bodies, well past the old limit of 32: every third one colored.
        let colors: Vec<[f32; 4]> = (0..300).map(|i| if i % 3 == 0 { [i as f32 / 300.0, 0.5, 0.25, 1.0] } else { [0.0; 4] }).collect();
        let texels = body_texels(&colors, &[2, 33, 299]);
        assert_eq!(texels.len(), 2 * BODY_TABLE_WIDTH);
        assert_eq!(texels[297], [0.99, 0.5, 0.25, 1.0]);
        assert_eq!(texels[33], [0.11, 0.5, 0.25, 3.0], "colored and selected");
        assert_eq!(texels[2], [0.0, 0.0, 0.0, 2.0], "selected, default gray");
        assert_eq!(texels[299][3], 2.0);
        assert_eq!(texels[1], [0.0; 4]);
        // A selected body past the colors still gets a texel.
        assert_eq!(body_texels(&[], &[700])[700][3], 2.0);
    }
}
