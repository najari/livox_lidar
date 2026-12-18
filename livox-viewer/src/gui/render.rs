//! Point cloud renderer drawn inside egui through an egui_glow paint callback.
//!
//! The GPU buffer mirrors `cloud::PointRing` slot for slot. Each frame the app stages only
//! the slots written since the last frame; the callback uploads them with glBufferSubData.
//! Accumulation window, colouring and tag filtering are shader uniforms.

use std::sync::{Arc, Mutex};

use eframe::glow::{self, HasContext};

use crate::cloud::PointRing;
use crate::protocol::PointBatch;

pub const POINT_VS: &str = r#"layout(location = 0) in vec4 a_pos_t;   // x, y, z (m), t (s, relative)
layout(location = 1) in uvec2 a_rt;     // reflectivity, tag
uniform mat4 u_mvp;
uniform float u_now;
uniform float u_window;
uniform int u_mode;
uniform int u_hide_tag;
uniform float u_size;
uniform vec2 u_range;
uniform int u_ground;                   // 0 off, 1 grey, 2 hidden (tag bit 7 = ground)
out vec3 v_color;

vec3 turbo(float x) {
    // Polynomial fit of Google's Turbo colormap.
    x = clamp(x, 0.0, 1.0);
    vec4 kr = vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
    vec4 kg = vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
    vec4 kb = vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
    vec2 kr2 = vec2(-152.94239396, 59.28637943);
    vec2 kg2 = vec2(4.27729857, 2.82956604);
    vec2 kb2 = vec2(-89.90310912, 27.34824973);
    vec4 v4 = vec4(1.0, x, x * x, x * x * x);
    vec2 v2 = v4.zw * v4.z;
    return vec3(dot(v4, kr) + dot(v2, kr2), dot(v4, kg) + dot(v2, kg2), dot(v4, kb) + dot(v2, kb2));
}

void main() {
    float age = u_now - a_pos_t.w;
    bool ground = (a_rt.y & 128u) != 0u;
    if (age > u_window || age < -0.5 || (u_hide_tag == 1 && (a_rt.y & 63u) != 0u) || (u_ground == 2 && ground)) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);   // outside the clip volume
        gl_PointSize = 1.0;
        v_color = vec3(0.0);
        return;
    }
    gl_Position = u_mvp * vec4(a_pos_t.xyz, 1.0);
    gl_PointSize = u_size;
    float v;
    if (u_mode == 0) {
        // Livox: 0-150 diffuse targets, 151-255 retro-reflectors; give diffuse most of the scale.
        float r = float(a_rt.x);
        v = r <= 150.0 ? r / 150.0 * 0.8 : 0.8 + (r - 150.0) / 105.0 * 0.2;
    } else if (u_mode == 1) {
        v = (length(a_pos_t.xyz) - u_range.x) / (u_range.y - u_range.x);
    } else {
        v = (a_pos_t.z - u_range.x) / (u_range.y - u_range.x);
    }
    v_color = u_mode == 3 ? vec3(0.85, 0.88, 0.92) : turbo(v);
    if (u_ground == 1 && ground) {
        v_color = vec3(0.42, 0.40, 0.37);
    }
}
"#;

pub const POINT_FS: &str = r#"in vec3 v_color;
out vec4 frag;
uniform int u_round;
void main() {
    if (u_round == 1) {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
    }
    frag = vec4(v_color, 1.0);
}
"#;

const LINE_VS: &str = r#"layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_color;
uniform mat4 u_mvp;
out vec3 v_color;
void main() { gl_Position = u_mvp * vec4(a_pos, 1.0); v_color = a_color; }
"#;

const LINE_FS: &str = r#"in vec3 v_color;
out vec4 frag;
void main() { frag = vec4(v_color, 1.0); }
"#;

/// GLSL 3.30 on the desktop, GLSL ES 3.00 in WebGL2. The shader bodies are the same.
#[cfg(not(target_arch = "wasm32"))]
const GLSL_HEADER: &str = "#version 330 core\n";
#[cfg(target_arch = "wasm32")]
const GLSL_HEADER: &str = "#version 300 es\nprecision highp float;\nprecision highp int;\n";

pub const COLOR_MODES: [(&str, &str); 4] = [("reflectivity", "반사도"), ("distance", "거리"), ("height", "높이"), ("single", "단색")];

pub fn color_mode_index(name: &str) -> i32 {
    COLOR_MODES.iter().position(|(k, _)| *k == name).unwrap_or(0) as i32
}

/// What the app hands to the paint callback for one frame.
#[derive(Clone, Copy, Debug)]
pub struct DrawParams {
    pub mvp: [f32; 16],
    pub now: f32,
    pub window_s: f32,
    pub color_mode: i32,
    pub hide_tagged: bool,
    pub point_size_px: f32,
    pub range: [f32; 2],
    pub grid: bool,
    pub grid_z: f32,
    /// 0 off, 1 grey, 2 hidden.
    pub ground: i32,
}

/// Slots to upload: offset in points, interleaved (x, y, z, t) and (refl, tag).
pub struct Upload {
    pub offset: usize,
    pub pos_t: Vec<f32>,
    pub rt: Vec<u8>,
}

/// Copy ring slots [a, b) for upload.
pub fn stage(ring: &PointRing, a: usize, b: usize) -> Upload {
    let mut pos_t = Vec::with_capacity((b - a) * 4);
    let mut rt = Vec::with_capacity((b - a) * 2);
    for i in a..b {
        let p = ring.xyz[i];
        pos_t.extend_from_slice(&[p[0], p[1], p[2], ring.t[i]]);
        rt.extend_from_slice(&[ring.refl[i], ring.tag[i]]);
    }
    Upload { offset: a, pos_t, rt }
}

/// Append a batch to the ring and queue the slots it changed for the next paint.
/// `staged_generation` is the caller's record of which ring generation the GPU holds.
pub fn append_and_stage(ring: &mut PointRing, gpu: &SharedGpu, staged_generation: &mut u64, b: &PointBatch) {
    let ranges = ring.append(b);
    let mut gpu = gpu.lock().unwrap();
    if *staged_generation != ring.generation {
        // ring was cleared (or first data): resend everything once
        gpu.pending.clear();
        gpu.pending.push(stage(ring, 0, ring.capacity));
        *staged_generation = ring.generation;
    } else {
        for (a, e) in ranges {
            gpu.pending.push(stage(ring, a, e));
        }
    }
}

/// GPU-side objects plus the uploads waiting for the next paint.
pub struct GpuCloud {
    pub capacity: usize,
    pub pending: Vec<Upload>,
    pub uploaded_bytes: u64,
    pub error: Option<String>,
    gl_objects: Option<GlObjects>,
    grid_z: f32,
}

struct GlObjects {
    prog: glow::Program,
    vao: glow::VertexArray,
    vbo_pos: glow::Buffer,
    vbo_rt: glow::Buffer,
    line_prog: glow::Program,
    line_vao: glow::VertexArray,
    line_vbo: glow::Buffer,
    line_count: i32,
}

pub type SharedGpu = Arc<Mutex<GpuCloud>>;

unsafe fn compile(gl: &glow::Context, vs: &str, fs: &str) -> Result<glow::Program, String> {
    unsafe {
        let prog = gl.create_program()?;
        let mut shaders = Vec::new();
        for (kind, src) in [(glow::VERTEX_SHADER, vs), (glow::FRAGMENT_SHADER, fs)] {
            let sh = gl.create_shader(kind)?;
            gl.shader_source(sh, &format!("{GLSL_HEADER}{src}"));
            gl.compile_shader(sh);
            if !gl.get_shader_compile_status(sh) {
                return Err(gl.get_shader_info_log(sh));
            }
            gl.attach_shader(prog, sh);
            shaders.push(sh);
        }
        gl.link_program(prog);
        if !gl.get_program_link_status(prog) {
            return Err(gl.get_program_info_log(prog));
        }
        for sh in shaders {
            gl.detach_shader(prog, sh);
            gl.delete_shader(sh);
        }
        Ok(prog)
    }
}

fn grid_lines(z: f32) -> Vec<f32> {
    let half = 20i32;
    let mut v = Vec::new();
    let mut line = |a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
        v.extend_from_slice(&[a[0], a[1], a[2], c[0], c[1], c[2], b[0], b[1], b[2], c[0], c[1], c[2]]);
    };
    for i in -half..=half {
        let c = if i % 5 == 0 { [0.30, 0.31, 0.34] } else { [0.19, 0.20, 0.22] };
        let (f, h) = (i as f32, half as f32);
        line([f, -h, z], [f, h, z], c);
        line([-h, f, z], [h, f, z], c);
    }
    line([0.0; 3], [1.5, 0.0, 0.0], [0.95, 0.30, 0.30]);
    line([0.0; 3], [0.0, 1.5, 0.0], [0.35, 0.85, 0.35]);
    line([0.0; 3], [0.0, 0.0, 1.5], [0.35, 0.55, 1.0]);
    v
}

impl GpuCloud {
    pub fn new(capacity: usize) -> SharedGpu {
        Arc::new(Mutex::new(Self { capacity, pending: Vec::new(), uploaded_bytes: 0, error: None, gl_objects: None, grid_z: f32::NAN }))
    }

    /// Create GL objects. Called once with the eframe glow context.
    pub fn init(&mut self, gl: &glow::Context) {
        match unsafe { self.create(gl) } {
            Ok(o) => self.gl_objects = Some(o),
            Err(e) => self.error = Some(format!("OpenGL 초기화 실패: {e}")),
        }
    }

    unsafe fn create(&mut self, gl: &glow::Context) -> Result<GlObjects, String> {
        unsafe {
            let prog = compile(gl, POINT_VS, POINT_FS)?;
            let line_prog = compile(gl, LINE_VS, LINE_FS)?;
            let vao = gl.create_vertex_array()?;
            gl.bind_vertex_array(Some(vao));
            let vbo_pos = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_pos));
            gl.buffer_data_size(glow::ARRAY_BUFFER, (self.capacity * 16) as i32, glow::DYNAMIC_DRAW);
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 4, glow::FLOAT, false, 16, 0);
            let vbo_rt = gl.create_buffer()?;
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_rt));
            gl.buffer_data_size(glow::ARRAY_BUFFER, (self.capacity * 2) as i32, glow::DYNAMIC_DRAW);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_i32(1, 2, glow::UNSIGNED_BYTE, 2, 0);
            // Empty slots: t far in the past, so the shader hides them.
            let empty: Vec<f32> = [0.0, 0.0, 0.0, crate::cloud::EMPTY_T].repeat(self.capacity);
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_pos));
            gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, 0, bytes_of(&empty));
            gl.bind_vertex_array(None);
            let line_vao = gl.create_vertex_array()?;
            let line_vbo = gl.create_buffer()?;
            gl.bind_vertex_array(Some(line_vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(line_vbo));
            gl.enable_vertex_attrib_array(0);
            gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
            gl.enable_vertex_attrib_array(1);
            gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);
            gl.bind_vertex_array(None);
            gl.bind_buffer(glow::ARRAY_BUFFER, None);
            Ok(GlObjects { prog, vao, vbo_pos, vbo_rt, line_prog, line_vao, line_vbo, line_count: 0 })
        }
    }

    pub fn paint(&mut self, gl: &glow::Context, p: &DrawParams) {
        let Some(o) = self.gl_objects.as_mut() else { return };
        unsafe {
            // background + depth for the view rect only (egui has the scissor set to it)
            gl.clear_color(0.07, 0.075, 0.085, 1.0);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LESS);
            gl.disable(glow::BLEND);

            if p.grid {
                if self.grid_z != p.grid_z {
                    let lines = grid_lines(p.grid_z);
                    gl.bind_buffer(glow::ARRAY_BUFFER, Some(o.line_vbo));
                    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes_of(&lines), glow::STATIC_DRAW);
                    o.line_count = (lines.len() / 6) as i32;
                    self.grid_z = p.grid_z;
                }
                gl.use_program(Some(o.line_prog));
                gl.uniform_matrix_4_f32_slice(gl.get_uniform_location(o.line_prog, "u_mvp").as_ref(), false, &p.mvp);
                gl.bind_vertex_array(Some(o.line_vao));
                gl.draw_arrays(glow::LINES, 0, o.line_count);
            }

            for u in self.pending.drain(..) {
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(o.vbo_pos));
                gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, (u.offset * 16) as i32, bytes_of(&u.pos_t));
                gl.bind_buffer(glow::ARRAY_BUFFER, Some(o.vbo_rt));
                gl.buffer_sub_data_u8_slice(glow::ARRAY_BUFFER, (u.offset * 2) as i32, &u.rt);
                self.uploaded_bytes += (u.pos_t.len() * 4 + u.rt.len()) as u64;
            }

            // WebGL2 always honours gl_PointSize and has neither switch.
            #[cfg(not(target_arch = "wasm32"))]
            {
                gl.enable(glow::PROGRAM_POINT_SIZE);
                gl.enable(0x8861); // GL_POINT_SPRITE: needed for gl_PointCoord in compatibility contexts
                let _ = gl.get_error(); // core contexts reject 0x8861; that is fine
            }
            let pr = o.prog;
            gl.use_program(Some(pr));
            let u = |n: &str| gl.get_uniform_location(pr, n);
            gl.uniform_matrix_4_f32_slice(u("u_mvp").as_ref(), false, &p.mvp);
            gl.uniform_1_f32(u("u_now").as_ref(), p.now);
            gl.uniform_1_f32(u("u_window").as_ref(), p.window_s);
            gl.uniform_1_i32(u("u_mode").as_ref(), p.color_mode);
            gl.uniform_1_i32(u("u_hide_tag").as_ref(), p.hide_tagged as i32);
            gl.uniform_1_f32(u("u_size").as_ref(), p.point_size_px);
            gl.uniform_2_f32(u("u_range").as_ref(), p.range[0], p.range[1]);
            gl.uniform_1_i32(u("u_round").as_ref(), (p.point_size_px >= 3.0) as i32);
            gl.uniform_1_i32(u("u_ground").as_ref(), p.ground);
            gl.bind_vertex_array(Some(o.vao));
            gl.draw_arrays(glow::POINTS, 0, self.capacity as i32);
            gl.bind_vertex_array(None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
            #[cfg(not(target_arch = "wasm32"))]
            gl.disable(glow::PROGRAM_POINT_SIZE);
        }
    }

    pub fn destroy(&mut self, gl: &glow::Context) {
        if let Some(o) = self.gl_objects.take() {
            unsafe {
                gl.delete_program(o.prog);
                gl.delete_program(o.line_prog);
                gl.delete_vertex_array(o.vao);
                gl.delete_vertex_array(o.line_vao);
                gl.delete_buffer(o.vbo_pos);
                gl.delete_buffer(o.vbo_rt);
                gl.delete_buffer(o.line_vbo);
            }
        }
    }
}

fn bytes_of(v: &[f32]) -> &[u8] {
    // f32 has no padding and any bit pattern is a valid u8.
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}
