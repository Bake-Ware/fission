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
    view: [f32; 4],
    hatch_u: [f32; 4],
    hatch_v: [f32; 4],
    style: [u32; 4],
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

/// A line with a width, for pictures ([`Frame::stroke`] says how wide).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct WideLine {
    pub a: [f32; 3],
    pub b: [f32; 3],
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

/// How bodies are drawn.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Style {
    #[default]
    Shaded,
    /// Lines only: strong where seen, faint where a body hides them.
    Wireframe,
    /// See-through bodies and all their lines.
    Xray,
}

/// The hatch on cut faces: two directions in their plane, and the mm
/// between lines.
#[derive(Clone, Copy, Debug)]
pub struct Hatch {
    pub u: Vec3,
    pub v: Vec3,
    pub spacing: f32,
}

#[derive(Default)]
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
    /// Appearance per display body.
    pub looks: Vec<BodyLook>,
    pub style: Style,
    /// Width of strokes in pixels, and how much of the world one pixel
    /// covers at distance 1 from the eye.
    pub stroke: [f32; 2],
    pub hatch: Option<Hatch>,
    /// One flat linear color behind everything, instead of the theme's gradient.
    pub background: Option<[f32; 3]>,
}

/// A body's appearance as the shader takes it. Colors are linear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyLook {
    /// Alpha 0: the default gray.
    pub color: [f32; 4],
    pub surface: Surface,
    /// Its cut faces: their color, and the hatch's slant (radians) and
    /// spacing (1: as [`Hatch::spacing`]).
    pub cap: [f32; 3],
    pub slant: f32,
    pub pitch: f32,
    /// From where the body is drawn back to where it was built (rows of a
    /// 3x4 matrix), so patterns stay put on a body a joint moves.
    pub rest: [[f32; 4]; 3],
}

/// What a body is made of, for the shader.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Surface {
    #[default]
    Plain,
    Printed { layer: f32, up: [f32; 3] },
    Clear { opacity: f32 },
    Metal { brushed: bool },
    Rubber,
    /// `up`: across the board's thickness.
    Circuit { up: [f32; 3] },
    /// A layer of the pictures given to [`ViewportRenderer::set_pictures`],
    /// the mm one copy covers, and a corner of the first copy.
    Picture { layer: u32, size: [f32; 2], origin: [f32; 3] },
}

impl Default for BodyLook {
    fn default() -> Self {
        BodyLook {
            color: [0.0; 4],
            surface: Surface::Plain,
            cap: [0.7, 0.7, 0.7],
            slant: 0.0,
            pitch: 1.0,
            rest: [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0]],
        }
    }
}

impl BodyLook {
    /// As the shader's `look_of` reads them. The first one's alpha says
    /// whether the body has a color (1) and whether it's selected (2).
    fn texels(&self, selected: bool) -> [[f32; 4]; BODY_TEXELS] {
        let c = self.color;
        let up_z = [0.0, 0.0, 1.0];
        let (kind, up) = match self.surface {
            Surface::Plain => ([0.0; 4], up_z),
            Surface::Printed { layer, up } => ([1.0, layer.max(1e-3), 0.0, 0.0], up),
            Surface::Clear { opacity } => ([2.0, opacity, 0.0, 0.0], up_z),
            Surface::Metal { brushed } => ([if brushed { 4.0 } else { 3.0 }, 0.0, 0.0, 0.0], up_z),
            Surface::Rubber => ([5.0, 0.0, 0.0, 0.0], up_z),
            Surface::Circuit { up } => ([6.0, 0.0, 0.0, 0.0], up),
            Surface::Picture { layer, size, .. } => ([7.0, size[0], size[1], layer as f32], up_z),
        };
        let has = if c[3] > 0.0 { 1.0 } else { 0.0 };
        let rgb = if c[3] > 0.0 { [c[0], c[1], c[2]] } else { [0.0; 3] };
        [
            [rgb[0], rgb[1], rgb[2], has + if selected { 2.0 } else { 0.0 }],
            kind,
            [up[0], up[1], up[2], self.pitch],
            [self.cap[0], self.cap[1], self.cap[2], self.slant],
            self.rest[0],
            self.rest[1],
            self.rest[2],
            match self.surface {
                Surface::Picture { origin: [x, y, z], .. } => [x, y, z, 0.0],
                _ => [0.0; 4],
            },
        ]
    }
}

/// Texels per row of the body table, and per body.
const BODY_TABLE_WIDTH: usize = 256;
const BODY_TEXELS: usize = 8;
/// A face id keeps its body in 16 bits (see `pick::pack_id`), so this many
/// bodies can be told apart at all.
const MAX_BODIES: usize = 0xFFFE;

/// The body table's texels, in whole rows.
fn body_texels(looks: &[BodyLook], selected: &[u32]) -> Vec<[f32; 4]> {
    let count = looks.len().max(selected.iter().map(|&b| b as usize + 1).max().unwrap_or(0)).min(MAX_BODIES);
    let rows = (count.max(1) * BODY_TEXELS).div_ceil(BODY_TABLE_WIDTH);
    let mut texels = vec![[0.0f32; 4]; rows * BODY_TABLE_WIDTH];
    let picked: std::collections::HashSet<usize> = selected.iter().map(|&b| b as usize).collect();
    let plain = BodyLook::default();
    for (body, slot) in texels.chunks_exact_mut(BODY_TEXELS).enumerate().take(count) {
        slot.copy_from_slice(&looks.get(body).unwrap_or(&plain).texels(picked.contains(&body)));
    }
    texels
}

/// A body table of `rows` rows, and the bind group that shows it to the shader.
fn body_table(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    globals: &wgpu::Buffer,
    pictures: &wgpu::TextureView,
    sampler: &wgpu::Sampler,
    rows: u32,
) -> (wgpu::Texture, wgpu::BindGroup) {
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
            wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(pictures) },
            wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::Sampler(sampler) },
        ],
    });
    (texture, bind_group)
}

/// Pictures are scaled to this many pixels a side: layers of one texture
/// are all the same size. The mm they cover keep their proportions.
const PICTURE_SIDE: u32 = 1024;

/// Materials' pictures as the layers of one texture, with smaller copies for
/// when they're seen from afar.
fn picture_layers(device: &wgpu::Device, queue: Option<&wgpu::Queue>, pictures: &[CanvasImage]) -> wgpu::TextureView {
    let side = if pictures.is_empty() { 1 } else { PICTURE_SIDE };
    let levels = side.ilog2() + 1;
    let texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("pictures"),
        size: wgpu::Extent3d { width: side, height: side, depth_or_array_layers: pictures.len().max(1) as u32 },
        mip_level_count: levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    for (layer, picture) in pictures.iter().enumerate() {
        let (Some(queue), Some(mut image)) = (queue, image::RgbaImage::from_raw(picture.size[0], picture.size[1], picture.rgba.clone())) else { continue };
        for level in 0..levels {
            let size = side >> level;
            image = image::imageops::resize(&image, size, size, image::imageops::FilterType::Triangle);
            queue.write_texture(
                wgpu::TexelCopyTextureInfo {
                    texture: &texture,
                    mip_level: level,
                    origin: wgpu::Origin3d { x: 0, y: 0, z: layer as u32 },
                    aspect: wgpu::TextureAspect::All,
                },
                &image,
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * size), rows_per_image: None },
                wgpu::Extent3d { width: size, height: size, depth_or_array_layers: 1 },
            );
        }
    }
    texture.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() })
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
    /// [`BODY_TEXELS`] per display body: its look and whether it's selected.
    /// A texture and not a storage buffer, which GL-class devices lack.
    body_table: wgpu::Texture,
    /// What the table holds, to skip uploads when nothing changed.
    body_texels: Vec<[f32; 4]>,
    background: wgpu::RenderPipeline,
    faces_pipeline: wgpu::RenderPipeline,
    /// Faces into the depth buffer only, to tell hidden lines.
    depth_pipeline: wgpu::RenderPipeline,
    /// See-through faces: what they take from the light behind, and add.
    film_pipeline: wgpu::RenderPipeline,
    glow_pipeline: wgpu::RenderPipeline,
    strokes_pipeline: wgpu::RenderPipeline,
    strokes_behind_pipeline: wgpu::RenderPipeline,
    pictures: wgpu::TextureView,
    picture_sampler: wgpu::Sampler,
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
    /// Drawn instead of `edges` when there are any.
    strokes: Option<Geometry>,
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
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2Array,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let picture_sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("pictures"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let pictures = picture_layers(device, None, &[]);
        let (body_table, bind_group) = body_table(device, &layout, &globals, &pictures, &picture_sampler, 1);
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

        let face_layout = || {
            Some(wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<FaceVertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &face_attrs,
            })
        };
        let push_back = wgpu::DepthBiasState { constant: 2, slope_scale: 1.5, clamp: 0.0 };
        let triangles = wgpu::PrimitiveTopology::TriangleList;
        let over = |src_factor, dst_factor| {
            let part = wgpu::BlendComponent { src_factor, dst_factor, operation: wgpu::BlendOperation::Add };
            Some(wgpu::BlendState { color: part, alpha: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::Zero, dst_factor: wgpu::BlendFactor::One, operation: wgpu::BlendOperation::Add } })
        };
        // Keeps the color under it; only its depth counts.
        let untouched = over(wgpu::BlendFactor::Zero, wgpu::BlendFactor::One);
        let depth_pipeline =
            pipeline("depth", "face_vs", "film_depth_fs", &[face_layout()], triangles, depth(true, wgpu::CompareFunction::Less, push_back), untouched);
        // Not pushed back: a clear body lying on another shows all over it.
        let behind = || depth(false, wgpu::CompareFunction::Less, Default::default());
        let film_pipeline =
            pipeline("film", "face_vs", "film_fs", &[face_layout()], triangles, behind(), over(wgpu::BlendFactor::Dst, wgpu::BlendFactor::Zero));
        let glow_pipeline =
            pipeline("glow", "face_vs", "glow_fs", &[face_layout()], triangles, behind(), over(wgpu::BlendFactor::One, wgpu::BlendFactor::OneMinusSrc));
        let stroke_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4];
        let stroke_layout = || {
            Some(wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<WideLine>() as u64,
                step_mode: wgpu::VertexStepMode::Instance,
                attributes: &stroke_attrs,
            })
        };
        let strokes_pipeline = pipeline(
            "strokes",
            "stroke_vs",
            "stroke_fs",
            &[stroke_layout()],
            triangles,
            depth(false, wgpu::CompareFunction::LessEqual, Default::default()),
            Some(wgpu::BlendState::ALPHA_BLENDING),
        );
        let strokes_behind_pipeline = pipeline(
            "strokes behind",
            "stroke_vs",
            "stroke_behind_fs",
            &[stroke_layout()],
            triangles,
            depth(false, wgpu::CompareFunction::Greater, Default::default()),
            Some(wgpu::BlendState::ALPHA_BLENDING),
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
            depth_pipeline,
            film_pipeline,
            glow_pipeline,
            strokes_pipeline,
            strokes_behind_pipeline,
            pictures,
            picture_sampler,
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
            strokes: None,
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

    /// Draw these lines, with a width, instead of the meshes' thin edges.
    pub fn set_strokes(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, strokes: &[WideLine]) {
        self.strokes = upload(device, queue, self.strokes.take(), "strokes", strokes);
    }

    /// The pictures [`Surface::Picture`] names by index.
    pub fn set_pictures(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, pictures: &[CanvasImage]) {
        self.pictures = picture_layers(device, Some(queue), pictures);
        let rows = self.body_table.height();
        (self.body_table, self.bind_group) = body_table(device, &self.layout, &self.globals, &self.pictures, &self.picture_sampler, rows);
        self.body_texels.clear();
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
        read_pixels(device, queue, &targets.resolve_texture)
    }

    fn draw(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, frame: &Frame) {
        let texels = body_texels(&frame.looks, &frame.selected_bodies);
        let rows = (texels.len() / BODY_TABLE_WIDTH) as u32;
        if rows > self.body_table.height() {
            (self.body_table, self.bind_group) = body_table(device, &self.layout, &self.globals, &self.pictures, &self.picture_sampler, rows);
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
            bodies: [(self.body_texels.len() / BODY_TEXELS) as u32, 0, 0, 0],
            clip: frame.clip.map_or([0.0; 4], |c| c.to_array()),
            bg_top: Vec3::from(frame.background.unwrap_or(crate::ui::theme::palette().bg_top)).extend(1.0).to_array(),
            bg_bottom: Vec3::from(frame.background.unwrap_or(crate::ui::theme::palette().bg_bottom)).extend(1.0).to_array(),
            theme: [if crate::ui::theme::is_dark() { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0],
            view: [targets.size[0] as f32, targets.size[1] as f32, frame.stroke[0], frame.stroke[1]],
            hatch_u: frame.hatch.map_or([0.0; 4], |h| h.u.extend(h.spacing.max(1e-6)).to_array()),
            hatch_v: frame.hatch.map_or([0.0; 4], |h| h.v.extend(0.0).to_array()),
            style: [frame.style as u32, 0, 0, 0],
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
            // See-through bodies go over the grid.
            if let Some(grid) = &self.grid {
                pass.set_vertex_buffer(0, grid.vertices.slice(..));
                pass.draw(0..grid.count, 0..1);
            }
            let dark = crate::ui::theme::is_dark();
            let clear = frame.looks.iter().any(|l| matches!(l.surface, Surface::Clear { .. }));
            let layers: &[&wgpu::RenderPipeline] = match frame.style {
                Style::Shaded if clear => &[&self.film_pipeline, &self.glow_pipeline],
                Style::Shaded => &[],
                Style::Wireframe => &[&self.depth_pipeline],
                Style::Xray if dark => &[&self.glow_pipeline],
                Style::Xray => &[&self.film_pipeline],
            };
            if let Some(faces) = &self.faces {
                pass.set_vertex_buffer(0, faces.vertices.slice(..));
                for pipeline in layers {
                    pass.set_pipeline(pipeline);
                    pass.draw(0..faces.count, 0..1);
                }
            }
            if let Some(strokes) = &self.strokes {
                pass.set_vertex_buffer(0, strokes.vertices.slice(..));
                if frame.style == Style::Wireframe {
                    pass.set_pipeline(&self.strokes_behind_pipeline);
                    pass.draw(0..6, 0..strokes.count);
                }
                pass.set_pipeline(&self.strokes_pipeline);
                pass.draw(0..6, 0..strokes.count);
            } else if let Some(edges) = &self.edges {
                pass.set_pipeline(&self.lines_pipeline);
                pass.set_vertex_buffer(0, edges.vertices.slice(..));
                pass.draw(0..edges.count, 0..1);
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

/// A texture's RGBA8 rows, copied back from the GPU (empty if that fails).
pub fn read_pixels(device: &wgpu::Device, queue: &wgpu::Queue, texture: &wgpu::Texture) -> Vec<u8> {
    let size = [texture.width(), texture.height()];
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
        texture.as_image_copy(),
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
    fn every_body_keeps_its_look_and_selection() {
        // Nothing to show still makes one row.
        assert_eq!(body_texels(&[], &[]).len(), BODY_TABLE_WIDTH);
        // 300 bodies, well past the old limit of 32: every third one colored.
        let looks: Vec<BodyLook> = (0..300)
            .map(|i| BodyLook { color: if i % 3 == 0 { [i as f32 / 300.0, 0.5, 0.25, 1.0] } else { [0.0; 4] }, slant: i as f32, ..Default::default() })
            .collect();
        let texels = body_texels(&looks, &[2, 33, 299]);
        assert_eq!(texels.len(), (300 * BODY_TEXELS).div_ceil(BODY_TABLE_WIDTH) * BODY_TABLE_WIDTH);
        let color = |b: usize| texels[b * BODY_TEXELS];
        assert_eq!(color(297), [0.99, 0.5, 0.25, 1.0]);
        assert_eq!(color(33), [0.11, 0.5, 0.25, 3.0], "colored and selected");
        assert_eq!(color(2), [0.0, 0.0, 0.0, 2.0], "selected, default gray");
        assert_eq!(color(299)[3], 2.0);
        assert_eq!(color(1), [0.0; 4]);
        assert_eq!(texels[123 * BODY_TEXELS + 3][3], 123.0, "its own hatch");
        // A selected body past the looks still gets its texels.
        assert_eq!(body_texels(&[], &[700])[700 * BODY_TEXELS][3], 2.0);
    }
}
