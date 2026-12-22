struct Globals {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    // ids[0].x: hovered face id; the other 15 slots: selected face ids (0 = none)
    ids: array<vec4<u32>, 4>,
    // x: how many bodies the body table holds
    bodies: vec4<u32>,
    // Section plane: keep where dot(xyz, p) <= w; off when xyz is zero.
    clip: vec4<f32>,
    // Background gradient; theme.x is 1 in dark mode.
    bg_top: vec4<f32>,
    bg_bottom: vec4<f32>,
    theme: vec4<f32>,
    // Image width and height in pixels, line width in pixels, and how much
    // of the world a pixel covers at distance 1 from the eye.
    view: vec4<f32>,
    // Two directions in the section plane, for the hatch on cut faces;
    // hatch_u.w: mm between its lines.
    hatch_u: vec4<f32>,
    hatch_v: vec4<f32>,
    // x: 0 shaded, 1 wireframe, 2 x-ray
    style: vec4<u32>,
};

fn is_clipped(p: vec3<f32>) -> bool {
    return dot(globals.clip.xyz, globals.clip.xyz) > 0.0 && dot(globals.clip.xyz, p) > globals.clip.w;
}

fn is_selected(id: u32) -> bool {
    if (id == 0u) {
        return false;
    }
    for (var i = 1u; i < 16u; i = i + 1u) {
        if (globals.ids[i / 4u][i % 4u] == id) {
            return true;
        }
    }
    return false;
}

@group(0) @binding(0) var<uniform> globals: Globals;
// Eight texels per display body, 256 to a row (see `BodyLook::texels`).
@group(0) @binding(1) var body_table: texture_2d<f32>;
// Pictures that materials lay on bodies, one per layer.
@group(0) @binding(2) var pictures: texture_2d_array<f32>;
@group(0) @binding(3) var picture_sampler: sampler;

const PLAIN: u32 = 0u;
const PRINTED: u32 = 1u;
const CLEAR: u32 = 2u;
const METAL: u32 = 3u;
const BRUSHED: u32 = 4u;
const RUBBER: u32 = 5u;
const CIRCUIT: u32 = 6u;
const PICTURE: u32 = 7u;

struct Look {
    // Linear rgb; `colored` when the body has one of its own.
    color: vec3<f32>,
    colored: bool,
    selected: bool,
    kind: u32,
    // printed: layer height; clear: opacity; picture: width, height, layer.
    params: vec3<f32>,
    // The way it was printed, or across a board's thickness.
    up: vec3<f32>,
    // Its cut faces: their color, and the slant and spacing of the hatch.
    cap: vec3<f32>,
    slant: f32,
    pitch: f32,
    // Where a picture's first copy starts.
    origin: vec3<f32>,
};

fn body_texel(body: u32, k: u32) -> vec4<f32> {
    let i = body * 8u + k;
    return textureLoad(body_table, vec2<i32>(i32(i % 256u), i32(i / 256u)), 0);
}

fn look_of(id: u32) -> Look {
    var out: Look;
    out.color = vec3<f32>(0.70, 0.73, 0.77);
    out.cap = out.color;
    out.up = vec3<f32>(0.0, 0.0, 1.0);
    out.pitch = 1.0;
    let body = (id >> 16u) - 1u;
    if (body >= globals.bodies.x) {
        return out;
    }
    let color = body_texel(body, 0u);
    let kind = body_texel(body, 1u);
    let up = body_texel(body, 2u);
    let cap = body_texel(body, 3u);
    out.colored = color.a == 1.0 || color.a == 3.0;
    if (out.colored) {
        out.color = color.rgb;
    }
    out.selected = color.a >= 2.0;
    out.kind = u32(kind.x);
    out.params = kind.yzw;
    out.up = up.xyz;
    out.pitch = up.w;
    out.cap = cap.rgb;
    out.slant = cap.a;
    out.origin = body_texel(body, 7u).xyz;
    return out;
}

// The same, with the face's own colour where the body has none: a library
// part shows the colours in its file until it's given another.
fn look_in(face: FaceOut) -> Look {
    var out = look_of(face.id);
    if (!out.colored && face.color.a > 0.0) {
        out.color = face.color.rgb;
        out.colored = true;
    }
    return out;
}

// From where a joint has moved a body to back to where it was built, so its
// pattern moves with it. w: 1 for points, 0 for directions.
fn at_rest(id: u32, p: vec4<f32>) -> vec3<f32> {
    let body = (id >> 16u) - 1u;
    return vec3<f32>(dot(body_texel(body, 4u), p), dot(body_texel(body, 5u), p), dot(body_texel(body, 6u), p));
}

fn is_cap(id: u32) -> bool {
    return (id & 0xffffu) == 0xffffu;
}

// ---- background: vertical gradient, drawn as one oversized triangle ----

struct BgOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) t: f32,
};

@vertex
fn bg_vs(@builtin(vertex_index) i: u32) -> BgOut {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    var out: BgOut;
    out.pos = vec4<f32>(uv * 2.0 - 1.0, 1.0, 1.0);
    out.t = uv.y;
    return out;
}

@fragment
fn bg_fs(in: BgOut) -> @location(0) vec4<f32> {
    return vec4<f32>(mix(globals.bg_bottom.rgb, globals.bg_top.rgb, clamp(in.t, 0.0, 1.0)), 1.0);
}

// ---- shaded faces ----

struct FaceIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) id: u32,
    // The face's own colour, if its alpha is 1.
    @location(3) color: vec4<f32>,
};

struct FaceOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) @interpolate(flat) id: u32,
    @location(3) @interpolate(flat) color: vec4<f32>,
};

@vertex
fn face_vs(in: FaceIn) -> FaceOut {
    var out: FaceOut;
    out.clip = globals.view_proj * vec4<f32>(in.pos, 1.0);
    out.world = in.pos;
    out.normal = in.normal;
    out.id = in.id;
    out.color = in.color;
    return out;
}

// ---- materials ----

fn hash1(x: f32) -> f32 {
    return fract(sin(x * 127.1) * 43758.5453);
}

fn hash2(p: vec2<f32>) -> f32 {
    return fract(sin(dot(p, vec2<f32>(127.1, 311.7))) * 43758.5453);
}

// Smooth noise along a line, -1..1.
fn noise1(x: f32) -> f32 {
    let i = floor(x);
    let f = x - i;
    return mix(hash1(i), hash1(i + 1.0), f * f * (3.0 - 2.0 * f)) * 2.0 - 1.0;
}

fn noise2(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = p - i;
    let u = f * f * (3.0 - 2.0 * f);
    let a = mix(hash2(i), hash2(i + vec2<f32>(1.0, 0.0)), u.x);
    let b = mix(hash2(i + vec2<f32>(0.0, 1.0)), hash2(i + vec2<f32>(1.0, 1.0)), u.x);
    return mix(a, b, u.y) * 2.0 - 1.0;
}

// Detail finer than the pixels would shimmer. Draw it at the finest doubling
// of its size that spans `least` pixels: x that size, y the next one, z how
// far to blend from the first to the second.
fn visible_size(size: f32, pixel: f32, least: f32) -> vec3<f32> {
    let level = max(log2(least * max(pixel, 1e-9) / size), 0.0);
    let finer = size * exp2(floor(level));
    return vec3<f32>(finer, finer * 2.0, fract(level));
}

// Slope of ridges `size` apart at height h (blended over visible sizes).
fn ridges(h: f32, size: f32, pixel: f32) -> f32 {
    let s = visible_size(size, pixel, 6.0);
    let tau = 6.2831853;
    return mix(cos(tau * h / s.x), cos(tau * h / s.y), s.z);
}

struct Surface {
    color: vec3<f32>,
    normal: vec3<f32>,
    // Highlight strength and tightness.
    shine: f32,
    tight: f32,
    // 1: reflects its surroundings, as metal does.
    mirror: f32,
};

// The two coordinates across axis k.
fn across(p: vec3<f32>, k: u32) -> vec2<f32> {
    if (k == 0u) {
        return p.yz;
    }
    if (k == 1u) {
        return p.xz;
    }
    return p.xy;
}

fn main_axis(n: vec3<f32>) -> u32 {
    let a = abs(n);
    if (a.z >= a.x && a.z >= a.y) {
        return 2u;
    }
    return select(1u, 0u, a.x >= a.y);
}

// A line `d` away, half as wide as `half`, softened over a pixel.
fn line_cover(d: f32, half: f32, pixel: f32) -> f32 {
    return clamp((half - d) / max(pixel, 1e-6) + 0.5, 0.0, 1.0);
}

// Traces and pads on 2.54 mm tiles: x how much copper trace, y how much pad.
fn copper(p: vec2<f32>, pixel: f32) -> vec2<f32> {
    let q = p / 2.54;
    let cell = floor(q);
    let f = (q - cell - 0.5) * 2.54;
    let r = hash2(cell);
    // Each tile joins the middles of its sides at 45 degrees, one way or the
    // other, so traces run on from tile to tile.
    let g = select(vec2<f32>(f.x, f.y), vec2<f32>(-f.x, f.y), r < 0.5);
    let diagonal = abs(abs(g.x + g.y) - 1.27) * 0.7071;
    var trace = line_cover(diagonal, 0.16, pixel);
    var pad = 0.0;
    if (r > 0.86 || r < 0.07) {
        let d = length(f);
        pad = line_cover(d, 0.62, pixel) * (1.0 - line_cover(d, 0.28, pixel));
        let stub = min(abs(f.x), abs(f.y));
        trace = max(trace * step(0.5, fract(r * 37.0)), line_cover(stub, 0.16, pixel));
    }
    return vec2<f32>(trace, pad);
}

fn surface_of(look: Look, id: u32, world: vec3<f32>, normal: vec3<f32>, dx: vec3<f32>, dy: vec3<f32>) -> Surface {
    var s: Surface;
    s.color = look.color;
    s.normal = normal;
    s.shine = 0.18;
    s.tight = 48.0;
    s.mirror = 0.0;
    if (look.kind == PLAIN || look.kind == CLEAR) {
        return s;
    }
    let q = at_rest(id, vec4<f32>(world, 1.0));
    let m = normalize(at_rest(id, vec4<f32>(normal, 0.0)));
    let qx = at_rest(id, vec4<f32>(dx, 0.0));
    let qy = at_rest(id, vec4<f32>(dy, 0.0));
    let pixel = max(length(qx), length(qy));
    let axis = main_axis(m);
    if (look.kind == PRINTED) {
        // Layers show on the sides; on tops, the strands of the last one.
        let rise = dot(m, look.up);
        let side = sqrt(max(1.0 - rise * rise, 0.0));
        let h_pixel = abs(dot(qx, look.up)) + abs(dot(qy, look.up));
        let layers = ridges(dot(q, look.up), look.params.x, h_pixel) * smoothstep(0.15, 0.6, side);
        let level = normalize(cross(look.up, select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(look.up.x) > 0.7)));
        let strand = normalize(level + cross(look.up, level));
        let strand_pixel = abs(dot(qx, strand)) + abs(dot(qy, strand));
        let strands = ridges(dot(q, strand), 0.45, strand_pixel) * smoothstep(0.9, 0.99, abs(rise));
        // Back to where the body is now: rotations' inverse is their transpose.
        let push = look.up * layers * 0.26 + strand * strands * 0.09;
        let body = (id >> 16u) - 1u;
        let turned = body_texel(body, 4u).xyz * push.x + body_texel(body, 5u).xyz * push.y + body_texel(body, 6u).xyz * push.z;
        s.normal = normalize(normal + turned);
        s.color = look.color * (1.0 - 0.05 * (1.0 + layers) - 0.02 * (1.0 + strands));
        s.shine = 0.12;
        s.tight = 24.0;
    } else if (look.kind == METAL || look.kind == BRUSHED) {
        s.mirror = 1.0;
        s.shine = 0.45;
        s.tight = 90.0;
        if (look.kind == BRUSHED) {
            let uv = across(q, axis);
            let v_pixel = abs(across(qx, axis).y) + abs(across(qy, axis).y);
            let z = visible_size(0.12, v_pixel, 2.0);
            let along = uv.x * 0.02;
            let grain = mix(noise2(vec2<f32>(along, uv.y / z.x)), noise2(vec2<f32>(along, uv.y / z.y)), z.z);
            s.color = look.color * (0.94 + 0.13 * grain);
            s.shine = 0.22;
            s.tight = 14.0;
            s.mirror = 0.7;
        }
    } else if (look.kind == RUBBER) {
        let z = visible_size(0.25, pixel, 2.5);
        let uv = across(q, axis);
        let grain = mix(noise2(uv / z.x), noise2(uv / z.y), z.z);
        s.color = look.color * (1.0 + 0.14 * grain);
        s.shine = 0.05;
        s.tight = 5.0;
    } else if (look.kind == CIRCUIT) {
        if (abs(dot(m, look.up)) < 0.6) {
            // The edge of the board: bare glass fibre.
            let layers = dot(q, look.up);
            s.color = vec3<f32>(0.50, 0.42, 0.20) * (0.92 + 0.08 * noise1(layers * 12.0));
            s.shine = 0.05;
        } else {
            let art = copper(across(q, main_axis(look.up)), pixel);
            s.color = mix(look.color, look.color * 1.9 + vec3<f32>(0.01, 0.03, 0.01), art.x * 0.8);
            s.color = mix(s.color, vec3<f32>(0.78, 0.55, 0.20), art.y);
            s.shine = 0.35;
            s.tight = 70.0;
        }
    } else if (look.kind == PICTURE) {
        var weight = pow(abs(m), vec3<f32>(6.0));
        weight = weight / (weight.x + weight.y + weight.z);
        var sum = vec3<f32>(0.0);
        for (var k = 0u; k < 3u; k = k + 1u) {
            // Upright, and read from outside on every side.
            let mirrored = select(1.0, -1.0, (m[k] < 0.0) != (k == 1u));
            let to_uv = vec2<f32>(mirrored, -1.0) / look.params.xy;
            let c = textureSampleGrad(pictures, picture_sampler, across(q - look.origin, k) * to_uv, i32(look.params.z), across(qx, k) * to_uv, across(qy, k) * to_uv);
            sum = sum + mix(vec3<f32>(1.0), c.rgb, c.a) * weight[k];
        }
        s.color = look.color * sum;
    }
    return s;
}

// A studio with a bright ceiling and two soft boxes, for metal to reflect.
fn studio(r: vec3<f32>) -> f32 {
    let sky = mix(0.32, 0.95, smoothstep(-0.5, 0.9, r.z));
    let box1 = smoothstep(0.75, 0.93, dot(r, normalize(vec3<f32>(0.35, -0.55, 0.65))));
    let box2 = smoothstep(0.82, 0.95, dot(r, normalize(vec3<f32>(-0.75, -0.2, 0.35))));
    return sky + 0.75 * box1 + 0.45 * box2;
}

fn brightness(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

const KEY_LIGHT: vec3<f32> = vec3<f32>(0.3504, -0.4505, 0.8209);

@fragment
fn face_fs(in: FaceOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    let dx = dpdx(in.world);
    let dy = dpdy(in.world);
    if (is_clipped(in.world)) {
        discard;
    }
    let look = look_in(in);
    if (is_cap(in.id)) {
        // A cut face: flat, in the body's color, hatched its own way.
        let dir = globals.hatch_u.xyz * cos(look.slant) + globals.hatch_v.xyz * sin(look.slant);
        let spacing = globals.hatch_u.w * look.pitch;
        let t = dot(in.world, dir) / spacing;
        let soft = clamp((abs(dot(dx, dir)) + abs(dot(dy, dir))) / spacing, 1e-5, 0.5);
        // Distance from the middle of the nearest line, in line spacings.
        let d = abs(fract(t) - 0.5);
        let stripe = clamp((0.11 - d) / soft + 0.5, 0.0, 1.0);
        let ink = select(look.cap * 0.42, look.cap * 1.6 + vec3<f32>(0.09), brightness(look.cap) < 0.05);
        return vec4<f32>(mix(look.cap, ink, stripe), 1.0);
    }
    // Only cut faces are solid outside the shaded style; clear bodies come after.
    if (globals.style.x != 0u || look.kind == CLEAR) {
        discard;
    }
    // Section caps: through the cut we see solids from inside (back faces).
    // Fill them flat with diagonal hatching, like Fusion's section view.
    let sectioned = dot(globals.clip.xyz, globals.clip.xyz) > 0.0;
    if (sectioned && !front) {
        let stripe = fract((in.clip.x + in.clip.y) / 9.0) < 0.22;
        let cap = mix(look.color, vec3<f32>(0.85, 0.45, 0.20), 0.35) * 0.85;
        return vec4<f32>(select(cap, cap * 0.6, stripe), 1.0);
    }
    let view_dir = normalize(globals.eye.xyz - in.world);
    var n = normalize(in.normal);
    // Two-sided: tessellated normals can point either way per face.
    if (dot(n, view_dir) < 0.0) {
        n = -n;
    }
    let s = surface_of(look, in.id, in.world, n, dx, dy);
    n = s.normal;
    var base = s.color;

    // Headlight plus a fixed key light from above, like a CAD studio setup.
    let diffuse = 0.55 * max(dot(n, view_dir), 0.0) + 0.25 * max(dot(n, KEY_LIGHT), 0.0);
    let half_vec = normalize(view_dir + KEY_LIGHT);
    let spec = s.shine * pow(max(dot(n, half_vec), 0.0), s.tight);

    if (look.selected) {
        base = mix(base, vec3<f32>(0.30, 0.62, 0.95), 0.55);
    }
    if (is_selected(in.id)) {
        base = vec3<f32>(0.30, 0.62, 0.95);
    } else if (in.id == globals.ids[0].x && in.id != 0u) {
        base = mix(base, vec3<f32>(0.45, 0.72, 1.0), 0.45);
    }

    let lit = base * (0.28 + diffuse);
    let mirrored = base * studio(reflect(-view_dir, n));
    return vec4<f32>(mix(lit, mirrored, 0.8 * s.mirror) + vec3<f32>(spec), 1.0);
}

// ---- see-through bodies ----
//
// Each layer multiplies what's behind it (as ink on film does), or adds
// light to it. Either comes out the same in any order, so bodies nested in
// bodies need no sorting and never flicker.

// How much of a layer is seen: little face on, a lot at a glancing angle, so
// walls and rims draw themselves.
fn glancing(in: FaceOut) -> f32 {
    let view_dir = normalize(globals.eye.xyz - in.world);
    let c = abs(dot(normalize(in.normal), view_dir));
    return pow(1.0 - c, 2.5);
}

@fragment
fn film_fs(in: FaceOut) -> @location(0) vec4<f32> {
    if (is_clipped(in.world) || is_cap(in.id)) {
        discard;
    }
    let look = look_in(in);
    if (globals.style.x == 2u) {
        // X-ray on a light ground: the body's color as ink, dark enough to show.
        var ink = select(vec3<f32>(0.22, 0.28, 0.36), look.color, look.colored);
        ink = ink * min(1.0, 0.38 / max(brightness(ink), 1e-3));
        return vec4<f32>(mix(vec3<f32>(1.0), ink, 0.10 + 0.62 * glancing(in)), 1.0);
    }
    if (look.kind != CLEAR) {
        discard;
    }
    let hides = clamp(look.params.x * 0.7 + 0.35 * glancing(in), 0.0, 1.0);
    let tint = mix(vec3<f32>(1.0), look.color, 0.35 + 0.65 * look.params.x);
    return vec4<f32>(tint * (1.0 - hides), 1.0);
}

// Only its depth is kept.
@fragment
fn film_depth_fs(in: FaceOut) -> @location(0) vec4<f32> {
    if (is_clipped(in.world)) {
        discard;
    }
    return vec4<f32>(0.0);
}

@fragment
fn glow_fs(in: FaceOut) -> @location(0) vec4<f32> {
    if (is_clipped(in.world) || is_cap(in.id)) {
        discard;
    }
    let look = look_in(in);
    if (globals.style.x == 2u) {
        // X-ray on a dark ground: the body glows in its color.
        var light = select(vec3<f32>(0.45, 0.60, 0.75), look.color, look.colored);
        light = light * max(1.0, 0.30 / max(brightness(light), 1e-2));
        return vec4<f32>(min(light, vec3<f32>(1.0)) * (0.05 + 0.50 * glancing(in)), 1.0);
    }
    if (look.kind != CLEAR) {
        discard;
    }
    let view_dir = normalize(globals.eye.xyz - in.world);
    var n = normalize(in.normal);
    if (dot(n, view_dir) < 0.0) {
        n = -n;
    }
    let half_vec = normalize(view_dir + KEY_LIGHT);
    let spec = 0.45 * pow(max(dot(n, half_vec), 0.0), 90.0);
    let hides = clamp(look.params.x * 0.7 + 0.35 * glancing(in), 0.0, 1.0);
    let milky = look.color * hides * (0.25 + 0.35 * max(dot(n, KEY_LIGHT), 0.0));
    return vec4<f32>(min(milky + vec3<f32>(spec), vec3<f32>(1.0)), 1.0);
}

// ---- lines: model edges, grid, axes ----

struct LineIn {
    @location(0) pos: vec3<f32>,
    @location(1) color: vec4<f32>,
};

struct LineOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) world: vec3<f32>,
};

@vertex
fn line_vs(in: LineIn) -> LineOut {
    var out: LineOut;
    out.clip = globals.view_proj * vec4<f32>(in.pos, 1.0);
    out.color = in.color;
    out.world = in.pos;
    return out;
}

@fragment
fn line_fs(in: LineOut) -> @location(0) vec4<f32> {
    // Model edges are the opaque lines; the grid and axes stay uncut.
    if (in.color.a > 0.99 && is_clipped(in.world)) {
        discard;
    }
    // Dark mode: the grid (faint, uncolored lines) turns light.
    if (globals.theme.x > 0.5 && in.color.a < 0.5) {
        return vec4<f32>(vec3<f32>(0.75, 0.78, 0.85), in.color.a * 0.8);
    }
    return in.color;
}

// ---- strokes: lines with a width, for pictures ----

struct StrokeIn {
    @location(0) a: vec3<f32>,
    @location(1) b: vec3<f32>,
    @location(2) color: vec4<f32>,
};

struct StrokeOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn stroke_vs(in: StrokeIn, @builtin(vertex_index) i: u32) -> StrokeOut {
    // Nearer the eye by about the line's own width, so the face it runs
    // along doesn't swallow half of it.
    let end = select(in.a, in.b, (i & 1u) == 1u);
    let to_eye = globals.eye.xyz - end;
    let pull = globals.view.w * globals.view.z * 1.2;
    let ca = globals.view_proj * vec4<f32>(in.a, 1.0);
    let cb = globals.view_proj * vec4<f32>(in.b, 1.0);
    var c = globals.view_proj * vec4<f32>(end + to_eye * min(pull, 0.02), 1.0);
    // Its direction on screen; ends behind the eye have none, so stay put.
    let safe_a = max(ca.w, 1e-4);
    let safe_b = max(cb.w, 1e-4);
    var along = (cb.xy / safe_b - ca.xy / safe_a) * globals.view.xy;
    if (dot(along, along) < 1e-10) {
        along = vec2<f32>(1.0, 0.0);
    }
    along = normalize(along);
    let across_line = vec2<f32>(-along.y, along.x);
    // Corners in the order 0 1 2, 2 1 3: odd at b; 2 and 3 on the far side.
    let corner = array<vec2<f32>, 6>(vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(-1.0, 1.0), vec2<f32>(1.0, -1.0), vec2<f32>(-1.0, 1.0), vec2<f32>(1.0, 1.0))[i];
    let shift = across_line * corner.y * globals.view.z;
    c = vec4<f32>(c.xy + shift / globals.view.xy * c.w, c.z, c.w);
    var out: StrokeOut;
    out.clip = c;
    out.color = in.color;
    return out;
}

@fragment
fn stroke_fs(in: StrokeOut) -> @location(0) vec4<f32> {
    return in.color;
}

// The same line where something is in front of it.
@fragment
fn stroke_behind_fs(in: StrokeOut) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color.rgb, in.color.a * 0.34);
}

// ---- canvases: reference images on planes ----

@group(1) @binding(0) var canvas_tex: texture_2d<f32>;
@group(1) @binding(1) var canvas_sampler: sampler;

struct CanvasIn {
    @location(0) pos: vec3<f32>,
    @location(1) uv: vec2<f32>,
    @location(2) opacity: f32,
};

struct CanvasOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
    @location(1) opacity: f32,
    @location(2) world: vec3<f32>,
};

@vertex
fn canvas_vs(in: CanvasIn) -> CanvasOut {
    var out: CanvasOut;
    out.clip = globals.view_proj * vec4<f32>(in.pos, 1.0);
    out.uv = in.uv;
    out.opacity = in.opacity;
    out.world = in.pos;
    return out;
}

@fragment
fn canvas_fs(in: CanvasOut) -> @location(0) vec4<f32> {
    if (is_clipped(in.world)) {
        discard;
    }
    let c = textureSample(canvas_tex, canvas_sampler, in.uv);
    return vec4<f32>(c.rgb, c.a * in.opacity);
}
