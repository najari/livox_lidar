//! Z-up orbit camera and the bit of 4x4 matrix math it needs (column-major, OpenGL style).

pub type Mat4 = [f32; 16];

fn idx(r: usize, c: usize) -> usize {
    c * 4 + r
}

pub fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut m = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            m[idx(r, c)] = (0..4).map(|k| a[idx(r, k)] * b[idx(k, c)]).sum();
        }
    }
    m
}

pub fn perspective(fovy_deg: f32, aspect: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (fovy_deg.to_radians() / 2.0).tan();
    let mut m = [0.0; 16];
    m[idx(0, 0)] = f / aspect;
    m[idx(1, 1)] = f;
    m[idx(2, 2)] = (far + near) / (near - far);
    m[idx(2, 3)] = 2.0 * far * near / (near - far);
    m[idx(3, 2)] = -1.0;
    m
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: [f32; 3]) -> [f32; 3] {
    let l = dot(a, a).sqrt().max(1e-12);
    [a[0] / l, a[1] / l, a[2] / l]
}

pub fn look_at(eye: [f32; 3], target: [f32; 3], up: [f32; 3]) -> Mat4 {
    let f = norm(sub(target, eye));
    let s = norm(cross(f, up));
    let u = cross(s, f);
    let mut m = [0.0; 16];
    for c in 0..3 {
        m[idx(0, c)] = s[c];
        m[idx(1, c)] = u[c];
        m[idx(2, c)] = -f[c];
    }
    m[idx(0, 3)] = -dot(s, eye);
    m[idx(1, 3)] = -dot(u, eye);
    m[idx(2, 3)] = dot(f, eye);
    m[idx(3, 3)] = 1.0;
    m
}

pub fn transform(m: &Mat4, p: [f32; 3]) -> [f32; 4] {
    let v = [p[0], p[1], p[2], 1.0];
    let mut o = [0.0; 4];
    for (r, out) in o.iter_mut().enumerate() {
        *out = (0..4).map(|k| m[idx(r, k)] * v[k]).sum();
    }
    o
}

#[derive(Debug, Clone)]
pub struct OrbitCamera {
    pub target: [f32; 3],
    pub distance: f32,
    pub azimuth: f32,   // degrees around +z
    pub elevation: f32, // degrees above the xy plane
    pub fov: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self { target: [0.0; 3], distance: 18.0, azimuth: -135.0, elevation: 35.0, fov: 50.0 }
    }
}

impl OrbitCamera {
    pub fn eye(&self) -> [f32; 3] {
        let (az, el) = (self.azimuth.to_radians(), self.elevation.to_radians());
        let d = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
        [self.target[0] + d[0] * self.distance, self.target[1] + d[1] * self.distance, self.target[2] + d[2] * self.distance]
    }

    pub fn view(&self) -> Mat4 {
        look_at(self.eye(), self.target, [0.0, 0.0, 1.0])
    }

    pub fn mvp(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.002).max(0.01);
        let far = (self.distance * 20.0).max(500.0);
        mul(&perspective(self.fov, aspect, near, far), &self.view())
    }

    pub fn rotate(&mut self, dx: f32, dy: f32) {
        self.azimuth -= dx * 0.4;
        self.elevation = (self.elevation + dy * 0.4).clamp(-89.0, 89.0);
    }

    pub fn pan(&mut self, dx: f32, dy: f32, height_px: f32) {
        let scale = 2.0 * self.distance * (self.fov.to_radians() / 2.0).tan() / height_px.max(1.0);
        let v = self.view();
        let right = [v[idx(0, 0)], v[idx(0, 1)], v[idx(0, 2)]];
        let up = [v[idx(1, 0)], v[idx(1, 1)], v[idx(1, 2)]];
        for k in 0..3 {
            self.target[k] += -right[k] * dx * scale + up[k] * dy * scale;
        }
    }

    pub fn zoom(&mut self, steps: f32) {
        self.distance = (self.distance * 0.85f32.powf(steps)).clamp(0.2, 400.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn target_projects_to_screen_centre_and_depth_order_holds() {
        let cam = OrbitCamera::default();
        let m = cam.mvp(1.5);
        let c = transform(&m, cam.target);
        assert!((c[0] / c[3]).abs() < 1e-5 && (c[1] / c[3]).abs() < 1e-5);
        // a point between the eye and the target is nearer (smaller NDC z)
        let e = cam.eye();
        let mid = [(e[0] + cam.target[0]) / 2.0, (e[1] + cam.target[1]) / 2.0, (e[2] + cam.target[2]) / 2.0];
        let n = transform(&m, mid);
        assert!(n[2] / n[3] < c[2] / c[3]);
        // +z points up on screen
        let up = transform(&m, [0.0, 0.0, 1.0]);
        assert!(up[1] / up[3] > 0.0);
    }
}
