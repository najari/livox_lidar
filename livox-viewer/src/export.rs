//! Binary PCD / PLY export (metres + reflectivity), and readers for tests.

use std::fs;
use std::io::{self, Write};
use std::path::Path;

fn records(xyz: &[[f32; 3]], refl: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(xyz.len() * 13);
    for (p, r) in xyz.iter().zip(refl) {
        for v in p {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.push(*r);
    }
    out
}

pub fn write_pcd(path: &Path, xyz: &[[f32; 3]], refl: &[u8]) -> io::Result<usize> {
    let n = xyz.len();
    let mut f = io::BufWriter::new(fs::File::create(path)?);
    write!(
        f,
        "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 1\nTYPE F F F U\n\
         COUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n"
    )?;
    f.write_all(&records(xyz, refl))?;
    f.flush()?;
    Ok(n)
}

pub fn write_ply(path: &Path, xyz: &[[f32; 3]], refl: &[u8]) -> io::Result<usize> {
    let n = xyz.len();
    let mut f = io::BufWriter::new(fs::File::create(path)?);
    write!(
        f,
        "ply\nformat binary_little_endian 1.0\ncomment livox-viewer export, units: metres\nelement vertex {n}\n\
         property float x\nproperty float y\nproperty float z\nproperty uchar intensity\nend_header\n"
    )?;
    f.write_all(&records(xyz, refl))?;
    f.flush()?;
    Ok(n)
}

/// PLY when the extension is .ply, PCD otherwise.
pub fn export(path: &Path, xyz: &[[f32; 3]], refl: &[u8]) -> io::Result<usize> {
    match path.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase).as_deref() {
        Some("ply") => write_ply(path, xyz, refl),
        _ => write_pcd(path, xyz, refl),
    }
}

/// Reads back what write_pcd / write_ply produced.
pub fn read_back(path: &Path) -> io::Result<(Vec<[f32; 3]>, Vec<u8>)> {
    let data = fs::read(path)?;
    let marker: &[u8] = if data.starts_with(b"ply") { b"end_header\n" } else { b"DATA binary\n" };
    let pos = data
        .windows(marker.len())
        .position(|w| w == marker)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "header end not found"))?;
    let body = &data[pos + marker.len()..];
    let mut xyz = Vec::new();
    let mut refl = Vec::new();
    for r in body.chunks_exact(13) {
        let f = |o: usize| f32::from_le_bytes(r[o..o + 4].try_into().unwrap());
        xyz.push([f(0), f(4), f(8)]);
        refl.push(r[12]);
    }
    Ok((xyz, refl))
}
