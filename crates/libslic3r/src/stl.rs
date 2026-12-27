//! 1:1 port of `libslic3r/Format/STL.{hpp,cpp}` (BambuStudio).
//!
//! C++ Reference:
//! - Format/STL.hpp
//! - Format/STL.cpp
//!
//! STL.cpp is a thin wrapper: it delegates the actual file parsing to
//! `TriangleMesh::ReadSTLFile` (which in turn calls admesh `stl_open` /
//! `TriangleMesh::from_stl`) and the writing to `TriangleMesh::write_binary` /
//! `TriangleMesh::write_ascii` (which call `its_write_stl_binary` /
//! `its_write_stl_ascii`). Those mesh methods are NOT yet ported as members of
//! the Rust `TriangleMesh` wrapper, so:
//!   * the STL *reader* is provided here as the free function `read_stl_file`,
//!     standing in for `TriangleMesh::ReadSTLFile` (STL.cpp:22) until that
//!     member is ported. Its binary/ASCII auto-detection and facet counting
//!     faithfully mirror admesh `stl_open_count_facets` (stlinit.cpp:53-152):
//!     the file is binary iff any byte in the 128-byte window past the header
//!     has its high bit set, and a binary file must have a size that is a whole
//!     number of 50-byte facets and at least `STL_MIN_FILE_SIZE` (284) bytes.
//!   * the STL *writers* delegate to the already-ported free functions
//!     `its_write_stl_ascii` / `its_write_stl_binary` in `triangle_mesh`,
//!     which are faithful translations of `TriangleMesh.cpp:1959-2020`.
//!
//! See the `divergences` notes in the port report for the parts of
//! `Model::add_object(name, path, mesh)` (ModelVolume / input_file / source /
//! default-extruder bookkeeping) that are not modelled by the Rust `Model`.

use crate::geometry::Point3F;
use crate::model::{Model, ModelObject};
use crate::normal_utils::{StlTriangleVertexIndices, StlVertex};
use crate::triangle_mesh::{its_write_stl_ascii, its_write_stl_binary, Triangle, TriangleMesh};
use crate::{Error, Result};

use std::collections::HashMap;
use std::path::Path;

// STL.cpp:9-13
#[cfg(target_os = "windows")]
const DIR_SEPARATOR: char = '\\';
#[cfg(not(target_os = "windows"))]
const DIR_SEPARATOR: char = '/';

/// C++ `ImportstlProgressFn` (admesh/stl.h:48-49):
/// `std::function<void(int current, int total, bool& cancel, std::string& model_id,
///  std::string& code, std::string& ml_region, std::string& ml_name, std::string& ml_id)>`.
///
/// The progress callback receives `(current, total)`; the remaining out-params
/// (`cancel` plus the model-id / code / ml_* strings) are threaded through the
/// admesh reader. They are not consumed by the Rust reader yet, so the type is
/// kept for signature parity at the `load_stl` boundary.
pub type ImportStlProgressFn = Box<dyn Fn(i32, i32) -> bool>;

// ---------------------------------------------------------------------------
// Binary STL constants (admesh layout, admesh/stl.h:34-74)
// ---------------------------------------------------------------------------

// admesh/stl.h:34 — `#define LABEL_SIZE 80`
const LABEL_SIZE: usize = 80;
// admesh/stl.h:36 — `#define NUM_FACET_SIZE 4`
const NUM_FACET_SIZE: usize = 4;
// admesh/stl.h:39 — `#define STL_MIN_FILE_SIZE 284`
const STL_MIN_FILE_SIZE: usize = 284;
// admesh/stl.h:74 — `#define SIZEOF_STL_FACET 50` (normal 12 + 3 vertices 36 + attribute 2)
const SIZEOF_STL_FACET: usize = 50;
// Default `custom_header_length` (STL.hpp:13, admesh uses LABEL_SIZE elsewhere).
const DEFAULT_CUSTOM_HEADER_LENGTH: usize = LABEL_SIZE;

// ---------------------------------------------------------------------------
// TriangleMesh::ReadSTLFile  (STL.cpp:22 -> TriangleMesh.cpp:215 -> stl_open)
// ---------------------------------------------------------------------------

/// Load an STL file (binary or ASCII) into a `TriangleMesh`.
///
/// Stands in for C++ `TriangleMesh::ReadSTLFile(input_file, repair=true, stlFn,
/// custom_header_length=80)` (TriangleMesh.cpp:215-221), which delegates to
/// admesh `stl_open` and `from_stl`. Returns `Err` on a read failure, matching
/// the C++ `false` return that `load_stl` turns into a `false` result.
///
/// FIDELITY-NOTE (out-of-file, TriangleMesh.cpp:215 / admesh): the binary/ASCII
/// detection and facet-count logic below faithfully mirror admesh
/// `stl_open_count_facets` (stlinit.cpp:53-152). The remaining `from_stl`
/// behaviour — `repair=true` mesh repair (fix-normals, remove-degenerate,
/// fill-holes) and admesh's tolerance-based shared-vertex generation
/// (`stl_generate_shared_vertices`) — is NOT reproduced here; this reader
/// dedups vertices by exact f32 bit pattern. Those belong to TriangleMesh.cpp /
/// admesh and are ported there, not in STL.cpp.
pub fn read_stl_file(path: &Path) -> Result<TriangleMesh> {
    read_stl_file_with_header_length(path, DEFAULT_CUSTOM_HEADER_LENGTH as i32)
}

/// Same as [`read_stl_file`] but with an explicit `custom_header_length`,
/// mirroring admesh `stl_open_count_facets`'s `custom_header_length` parameter
/// (stlinit.cpp:53) that `TriangleMesh::ReadSTLFile` (TriangleMesh.cpp:215)
/// threads through.
pub fn read_stl_file_with_header_length(
    path: &Path,
    custom_header_length: i32,
) -> Result<TriangleMesh> {
    let data =
        std::fs::read(path).map_err(|e| Error::IO(format!("Failed to read STL file: {}", e)))?;

    let (is_binary, header_size) = stl_file_type(&data, custom_header_length)?;
    if is_binary {
        read_stl_binary(&data, header_size)
    } else if crate::faithful_gate("STL_ASCII_ADMESH") {
        // STL_ASCII_ADMESH (on unless =0): read the ASCII facets as admesh does
        // (stlinit.cpp:126-148, 261-330) and run the same repair as the binary
        // reader (TriangleMesh::from_stl(repair=true)); =0 keeps the bit-pattern
        // vertex dedup without repair.
        read_stl_ascii_admesh(&data)
    } else {
        read_stl_ascii(&data)
    }
}

/// admesh `stl.stats.original_num_facets` after `stl_open` (stlinit.cpp:162-163): the facets the file states, before the
/// import drops any. `None` when the file cannot be read.
pub fn stl_original_num_facets(path: &Path) -> Option<usize> {
    let data = std::fs::read(path).ok()?;
    let (is_binary, header_size) = stl_file_type(&data, DEFAULT_CUSTOM_HEADER_LENGTH as i32).ok()?;
    Some(if is_binary { (data.len() - header_size) / SIZEOF_STL_FACET } else { stl_ascii_count_facets(&data) })
}

/// Whether the file is binary, and where its facets begin (admesh `stl_open_count_facets`, stlinit.cpp:65-93).
fn stl_file_type(data: &[u8], custom_header_length: i32) -> Result<(bool, usize)> {
    // admesh/stlinit.cpp:66 — `int header_size = custom_header_length + NUM_FACET_SIZE;`
    let header_size = custom_header_length.max(0) as usize + NUM_FACET_SIZE;

    // admesh/stlinit.cpp:67-73 — seek to `header_size`, then
    // `fread(chtest, sizeof(chtest)/*=128*/, 1, fp)`. fread returns the number
    // of *complete* 128-byte blocks read, so unless a full 128-byte window is
    // available past the header, it returns 0 and the file is rejected as empty.
    const CHTEST_SIZE: usize = 128;
    let window = match data.get(header_size..header_size + CHTEST_SIZE) {
        Some(w) => w,
        None => {
            return Err(Error::Mesh(
                "stl_open_count_facets: The input is an empty file".into(),
            ))
        }
    };

    // admesh/stlinit.cpp:74-80 — default to ASCII; classify as binary if any of
    // the 128 bytes past the header has the high bit set (> 127).
    let mut is_binary = window.iter().any(|&b| b > 127);

    // stlinit.cpp:81-93 — a binary file can have no byte above 127 there either; its size tells it apart.
    if !is_binary && crate::engine::engine().stl_binary_by_facet_count() {
        let count = &data[header_size - NUM_FACET_SIZE..header_size];
        let count = u32::from_le_bytes([count[0], count[1], count[2], count[3]]);
        is_binary = count > 0 && data.len() as u64 == header_size as u64 + u64::from(count) * SIZEOF_STL_FACET as u64;
    }
    Ok((is_binary, header_size))
}

/// Parse a binary STL from raw bytes.
///
/// `header_size` is `custom_header_length + NUM_FACET_SIZE` (the offset at which
/// the facet records begin), matching admesh `stl_open_count_facets`
/// (stlinit.cpp:66-94).
fn read_stl_binary(data: &[u8], header_size: usize) -> Result<TriangleMesh> {
    // admesh/stlinit.cpp:89 — reject files whose size doesn't line up with a
    // whole number of facets, or that are below STL_MIN_FILE_SIZE.
    let file_size = data.len();
    if file_size < header_size
        || (file_size - header_size) % SIZEOF_STL_FACET != 0
        || file_size < STL_MIN_FILE_SIZE
    {
        return Err(Error::Mesh(
            "stl_open_count_facets: The file has the wrong size.".into(),
        ));
    }
    // admesh/stlinit.cpp:94 — `num_facets = (file_size - header_size) / SIZEOF_STL_FACET;`
    let num_facets = (file_size - header_size) / SIZEOF_STL_FACET;

    // admesh/stlinit.cpp:100-108 — the uint32 following the header should hold
    // the facet count; admesh only logs a warning on mismatch, it does not fail.

    let body = &data[header_size..];
    if body.len() < num_facets * SIZEOF_STL_FACET {
        return Err(Error::Mesh("Binary STL truncated".into()));
    }

    // Faithful admesh repair (C++ TriangleMesh::from_stl(repair=true)): build
    // facet-soup, then degenerate-facet removal + exact-edge neighbor graph +
    // stl_generate_shared_vertices fan traversal. Matches C++ vert count exactly
    // (benchy 112569; was 112662 under the prior exact-f32-bit dedup which kept
    // the 552 degenerate facets + skipped shared-vertex generation).
    let read_v = |vo: usize| -> [f32; 3] {
        [
            f32::from_le_bytes([body[vo], body[vo + 1], body[vo + 2], body[vo + 3]]),
            f32::from_le_bytes([body[vo + 4], body[vo + 5], body[vo + 6], body[vo + 7]]),
            f32::from_le_bytes([body[vo + 8], body[vo + 9], body[vo + 10], body[vo + 11]]),
        ]
    };
    if crate::faithful_gate("STL_ADMESH_REPAIR_PIN") {
        // STL_ADMESH_REPAIR_PIN (on unless =0): stl_read's binary branch keeps the
        // facet normal (stlinit.cpp:249-262) and leaves a facet with a NaN vertex
        // as the zero facet (stlinit.cpp:319-328), then TriangleMesh::from_stl runs
        // admesh's whole import repair (TriangleMesh.cpp:102-235, stl_repair.rs).
        let read_f = |vo: usize| -> f32 {
            f32::from_le_bytes([body[vo], body[vo + 1], body[vo + 2], body[vo + 3]])
        };
        let mut facets = Vec::with_capacity(num_facets);
        for i in 0..num_facets {
            let o = i * SIZEOF_STL_FACET;
            let f = crate::stl_repair::StlFacet::new(
                [read_f(o), read_f(o + 4), read_f(o + 8)],
                read_v(o + 12),
                read_v(o + 24),
                read_v(o + 36),
            );
            let nan = f.vertex.iter().any(|p| p.iter().any(|c| c.is_nan()));
            facets.push(if nan { None } else { Some(f) });
        }
        let mut stl = crate::stl_repair::StlFile::from_read_facets(facets);
        let mut mesh = TriangleMesh::new();
        mesh.from_stl(&mut stl, true);
        return Ok(mesh);
    }
    let mut facet_soup = Vec::with_capacity(num_facets);
    for i in 0..num_facets {
        let o = i * SIZEOF_STL_FACET + 12;
        facet_soup.push(crate::stl_repair::make_facet(
            read_v(o),
            read_v(o + 12),
            read_v(o + 24),
        ));
    }
    let (vertices, idx, stats) = crate::stl_repair::repair_and_index(facet_soup);
    if std::env::var("REPAIR_DBG").is_ok() {
        eprintln!(
            "REPAIR_DBG_RUST facets={} verts={} degenerate={} conn3={} conn2={} conn1={}",
            stats.number_of_facets, vertices.len(), stats.degenerate_facets,
            stats.connected_facets_3_edge, stats.connected_facets_2_edge,
            stats.connected_facets_1_edge
        );
    }
    let indices: Vec<Triangle> = idx.iter().map(|t| Triangle::new(t[0], t[1], t[2])).collect();
    Ok(TriangleMesh::from_parts(vertices, indices))
}

/// Parse an ASCII STL from raw bytes.
fn read_stl_ascii(data: &[u8]) -> Result<TriangleMesh> {
    let text = String::from_utf8_lossy(data);
    let mut vertices: Vec<Point3F> = Vec::new();
    let mut indices: Vec<Triangle> = Vec::new();
    let mut vertex_map: HashMap<[u32; 3], u32> = HashMap::new();
    let mut face_verts: Vec<u32> = Vec::new();

    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("vertex") {
            let parts: Vec<&str> = trimmed.split_whitespace().collect();
            if parts.len() >= 4 {
                let x: f32 = parts[1].parse().unwrap_or(0.0);
                let y: f32 = parts[2].parse().unwrap_or(0.0);
                let z: f32 = parts[3].parse().unwrap_or(0.0);
                let key = [x.to_bits(), y.to_bits(), z.to_bits()];
                let idx = match vertex_map.get(&key) {
                    Some(&idx) => idx,
                    None => {
                        let idx = vertices.len() as u32;
                        vertices.push(Point3F::new(x as f64, y as f64, z as f64));
                        vertex_map.insert(key, idx);
                        idx
                    }
                };
                face_verts.push(idx);
            }
        } else if trimmed.starts_with("endfacet") {
            if face_verts.len() == 3 {
                indices.push(Triangle::new(face_verts[0], face_verts[1], face_verts[2]));
            }
            face_verts.clear();
        }
    }

    if vertices.is_empty() || indices.is_empty() {
        return Err(Error::Mesh("ASCII STL contains no geometry".into()));
    }

    Ok(TriangleMesh::from_parts(vertices, indices))
}

// admesh/stl.h:37 — `#define ASCII_LINES_PER_FACET 7`
const ASCII_LINES_PER_FACET: usize = 7;

/// The stdio calls admesh's ASCII reader makes (`fgets`, `fscanf` with literal,
/// `%*[^\n]`, `%31s` and `%f` directives), over the file's bytes. The file is
/// opened in text mode (stlinit.cpp:116): no newline translation on POSIX.
struct StdioScan<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> StdioScan<'a> {
    #[inline]
    fn is_space(c: u8) -> bool {
        // isspace() in the "C" locale (stl_open sets CNumericLocalesSetter).
        matches!(c, b' ' | b'\t' | b'\n' | b'\x0b' | b'\x0c' | b'\r')
    }
    #[inline]
    fn at_eof(&self) -> bool {
        self.pos >= self.data.len()
    }
    /// A whitespace directive of a scanf format: skips any amount of whitespace.
    fn skip_ws(&mut self) {
        while self.pos < self.data.len() && Self::is_space(self.data[self.pos]) {
            self.pos += 1;
        }
    }
    /// Literal characters of a scanf format (whitespace in `lit` is a whitespace
    /// directive). The matched prefix stays consumed on a mismatch, the
    /// mismatching character does not (one character of push-back).
    fn match_lit(&mut self, lit: &[u8]) -> bool {
        for &c in lit {
            if Self::is_space(c) {
                self.skip_ws();
            } else if self.pos < self.data.len() && self.data[self.pos] == c {
                self.pos += 1;
            } else {
                return false;
            }
        }
        true
    }
    /// `%*[^\n]`: at least one character that is not a newline.
    fn skip_not_newline(&mut self) -> bool {
        let start = self.pos;
        while self.pos < self.data.len() && self.data[self.pos] != b'\n' {
            self.pos += 1;
        }
        self.pos > start
    }
    /// `%31s`: skips whitespace, then 1 to 31 non-whitespace characters.
    fn scan_str(&mut self, max: usize) -> bool {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.data.len()
            && self.pos - start < max
            && !Self::is_space(self.data[self.pos])
        {
            self.pos += 1;
        }
        self.pos > start
    }
    /// `%f` into a `float`: skips whitespace, takes the longest prefix that is a
    /// decimal floating-point number (or `inf` / `infinity` / `nan`, any case) and
    /// converts it with `strtof` (correctly rounded; Rust's `parse::<f32>` is too).
    /// Hexadecimal floats are not taken (no STL writer emits them).
    fn scan_float(&mut self) -> Option<f32> {
        self.skip_ws();
        let d = self.data;
        let start = self.pos;
        let mut p = self.pos;
        if p < d.len() && (d[p] == b'+' || d[p] == b'-') {
            p += 1;
        }
        let word = |p: usize, w: &[u8]| -> bool {
            d.len() >= p + w.len() && d[p..p + w.len()].eq_ignore_ascii_case(w)
        };
        let neg = p > start && d[start] == b'-';
        if word(p, b"infinity") || word(p, b"inf") {
            self.pos = p + if word(p, b"infinity") { 8 } else { 3 };
            return Some(if neg { f32::NEG_INFINITY } else { f32::INFINITY });
        }
        if word(p, b"nan") {
            p += 3;
            // `nan(n-char-sequence)`
            if p < d.len() && d[p] == b'(' {
                let mut q = p + 1;
                while q < d.len() && (d[q].is_ascii_alphanumeric() || d[q] == b'_') {
                    q += 1;
                }
                if q < d.len() && d[q] == b')' {
                    p = q + 1;
                }
            }
            self.pos = p;
            return Some(f32::NAN);
        }
        let digits_start = p;
        while p < d.len() && d[p].is_ascii_digit() {
            p += 1;
        }
        let mut ndigits = p - digits_start;
        if p < d.len() && d[p] == b'.' {
            p += 1;
            let f0 = p;
            while p < d.len() && d[p].is_ascii_digit() {
                p += 1;
            }
            ndigits += p - f0;
        }
        if ndigits == 0 {
            return None;
        }
        if p < d.len() && (d[p] == b'e' || d[p] == b'E') {
            let mut q = p + 1;
            if q < d.len() && (d[q] == b'+' || d[q] == b'-') {
                q += 1;
            }
            let e0 = q;
            while q < d.len() && d[q].is_ascii_digit() {
                q += 1;
            }
            if q > e0 {
                p = q;
            }
        }
        let s = std::str::from_utf8(&d[start..p]).ok()?;
        // Rust's parser does not take a leading '+'.
        let s = s.strip_prefix('+').unwrap_or(s);
        let v = s.parse::<f32>().ok()?;
        self.pos = p;
        Some(v)
    }
    /// `fgets(buf, n, fp)`: up to `n - 1` bytes, through the first newline.
    /// `None` at end of file with nothing read.
    fn fgets(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.at_eof() {
            return None;
        }
        let start = self.pos;
        while self.pos < self.data.len() && self.pos - start < n - 1 {
            let c = self.data[self.pos];
            self.pos += 1;
            if c == b'\n' {
                break;
            }
        }
        Some(&self.data[start..self.pos])
    }
    /// `fscanf(fp, " <lit> %f %f %f")` with or without a trailing whitespace
    /// directive: the number of conversions, or -1 (EOF) on an input failure
    /// before the first one.
    fn scan_lit_3f(&mut self, lit: &[u8], trailing_ws: bool, out: &mut [f32; 3]) -> i32 {
        self.skip_ws();
        if self.at_eof() {
            return -1;
        }
        if !self.match_lit(lit) {
            return 0;
        }
        let mut n = 0;
        for o in out.iter_mut() {
            match self.scan_float() {
                Some(v) => {
                    *o = v;
                    n += 1;
                }
                None => {
                    if n == 0 && self.at_eof() {
                        return -1;
                    }
                    return n;
                }
            }
        }
        if trailing_ws {
            self.skip_ws();
        }
        n
    }
}

/// `stl_open_count_facets`'s ASCII branch (stlinit.cpp:126-148): the lines read
/// with `fgets(linebuf, 100, fp)` (a longer line is read in pieces, each counted),
/// not counting pieces of 4 characters or fewer nor those starting with `solid` /
/// `endsolid`, starting from 1, divided by `ASCII_LINES_PER_FACET`.
fn stl_ascii_count_facets(data: &[u8]) -> usize {
    let mut sc = StdioScan { data, pos: 0 };
    let mut num_lines: usize = 1;
    while let Some(line) = sc.fgets(100) {
        // strlen stops at an embedded NUL
        let len = line.iter().position(|&c| c == 0).unwrap_or(line.len());
        if len <= 4 {
            continue;
        }
        if line.starts_with(b"solid") || line.starts_with(b"endsolid") {
            continue;
        }
        num_lines += 1;
    }
    num_lines / ASCII_LINES_PER_FACET
}

/// Parse an ASCII STL as admesh does, then repair it as the binary reader does.
///
/// admesh/stlinit.cpp:126-148 (facet count), 157-330 (`stl_read`, ASCII branch:
/// per facet `endsolid` / `solid` skipped, `facet normal %31s %31s %31s`,
/// `outer loop`, three `vertex %f %f %f`, `endloop` and `endfacet` checked by
/// `fgets`; a syntax error fails the read; a facet with a NaN vertex keeps the
/// zero-initialised slot of `stl_allocate`, stlinit.cpp:319-328, 359-364), then
/// `TriangleMesh::from_stl(repair=true)` (TriangleMesh.cpp:215-221) through
/// `stl_repair::repair_and_index`, which maps -0 to +0 in the edge keys
/// (connect.cpp:72-84) as for binary files. The normals are parsed by admesh only
/// to be recomputed by the repair; the port's mesh does not keep them.
fn read_stl_ascii_admesh(data: &[u8]) -> Result<TriangleMesh> {
    let facets_num = stl_ascii_count_facets(data);
    let mut sc = StdioScan { data, pos: 0 };
    let full_repair = crate::faithful_gate("STL_ADMESH_REPAIR_PIN");
    let mut facets: Vec<Option<crate::stl_repair::StlFacet>> = Vec::with_capacity(facets_num);
    let mut facet_soup = Vec::with_capacity(facets_num);
    let syntax_error =
        || Error::Mesh("Something is syntactically very wrong with this ASCII STL! ".into());
    for _ in 0..facets_num {
        // stlinit.cpp:265-266: fscanf(fp, " endsolid%*[^\n]\n"), fscanf(fp, " solid%*[^\n]\n")
        for lit in [&b" endsolid"[..], &b" solid"[..]] {
            if sc.match_lit(lit) && sc.skip_not_newline() {
                sc.skip_ws();
            }
        }
        // stlinit.cpp:268: fscanf(fp, " facet normal %31s %31s %31s", ...)
        let mut normal_buf: Vec<Vec<u8>> = Vec::new();
        let res_normal = if sc.match_lit(b" facet normal") {
            let mut n = 0;
            for _ in 0..3 {
                let start = sc.pos;
                if !sc.scan_str(31) {
                    break;
                }
                let tok = &sc.data[start..sc.pos];
                let lead = tok.iter().take_while(|&&c| StdioScan::is_space(c)).count();
                normal_buf.push(tok[lead..].to_vec());
                n += 1;
            }
            n
        } else {
            0
        };
        // stlinit.cpp:270: fscanf(fp, " outer loop") == 0
        sc.skip_ws();
        let res_outer_loop = if sc.at_eof() {
            -1
        } else {
            sc.match_lit(b"outer loop");
            0
        };
        // stlinit.cpp:272-277
        let mut v = [[0.0_f32; 3]; 3];
        let res_vertex1 = sc.scan_lit_3f(b"vertex", false, &mut v[0]);
        let res_vertex2 = sc.scan_lit_3f(b"vertex", false, &mut v[1]);
        let res_vertex3 = sc.scan_lit_3f(b"vertex", true, &mut v[2]);
        // stlinit.cpp:280-288
        let line_ok = |buf: Option<&[u8]>, word: &[u8]| -> bool {
            match buf {
                Some(b) => {
                    b.len() > word.len()
                        && b.starts_with(word)
                        && matches!(b[word.len()], b'\r' | b'\n' | b' ' | b'\t')
                }
                None => false,
            }
        };
        let endloop_ok = line_ok(sc.fgets(2047), b"endloop");
        sc.skip_ws();
        let endfacet_ok = line_ok(sc.fgets(2047), b"endfacet");
        if res_normal != 3
            || res_outer_loop != 0
            || res_vertex1 != 3
            || res_vertex2 != 3
            || res_vertex3 != 3
            || !endloop_ok
            || !endfacet_ok
        {
            return Err(syntax_error());
        }
        // stlinit.cpp:319-330
        let someone_is_nan = v.iter().any(|p| p.iter().any(|c| c.is_nan()));
        if full_repair {
            // stlinit.cpp:302-310: each normal string through sscanf("%f"); a
            // mangled one resets the whole normal to zero.
            let mut normal = [0.0f32; 3];
            let mut ok = true;
            for k in 0..3 {
                let mut ns = StdioScan { data: &normal_buf[k], pos: 0 };
                match ns.scan_float() {
                    Some(x) => normal[k] = x,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                normal = [0.0; 3];
            }
            facets.push(if someone_is_nan {
                None
            } else {
                Some(crate::stl_repair::StlFacet::new(normal, v[0], v[1], v[2]))
            });
            continue;
        }
        if someone_is_nan {
            facet_soup.push(crate::stl_repair::make_facet([0.0; 3], [0.0; 3], [0.0; 3]));
            continue;
        }
        facet_soup.push(crate::stl_repair::make_facet(v[0], v[1], v[2]));
    }
    let (vertices, idx) = if full_repair {
        let mut stl = crate::stl_repair::StlFile::from_read_facets(facets);
        crate::stl_repair::from_stl(&mut stl, true)
    } else {
        let (vertices, idx, _stats) = crate::stl_repair::repair_and_index(facet_soup);
        (vertices, idx)
    };
    if vertices.is_empty() || idx.is_empty() {
        return Err(Error::Mesh("ASCII STL contains no geometry".into()));
    }
    let indices: Vec<Triangle> = idx.iter().map(|t| Triangle::new(t[0], t[1], t[2])).collect();
    Ok(TriangleMesh::from_parts(vertices, indices))
}

// ---------------------------------------------------------------------------
// load_stl  (STL.cpp:17-40)
// ---------------------------------------------------------------------------

/// Load an STL file into a provided model.
///
/// STL.cpp:17 — `bool load_stl(const char *path, Model *model, const char
/// *object_name_in, ImportstlProgressFn stlFn, int custom_header_length)`.
///
/// `object_name` corresponds to the C++ `object_name_in` (default `nullptr`),
/// `_stl_fn` to `stlFn` (default `nullptr`) and `_custom_header_length` to
/// `custom_header_length` (default `80`). Returns `false` if the file could not
/// be read or the mesh is empty.
pub fn load_stl(
    path: &Path,
    model: &mut Model,
    object_name: Option<&str>,
    _stl_fn: Option<ImportStlProgressFn>,
    custom_header_length: i32,
) -> bool {
    // STL.cpp:19
    //   TriangleMesh mesh;
    //   std::string design_id;
    let design_id = String::new();
    let _ = design_id;

    // STL.cpp:22-25
    //   if (!mesh.ReadSTLFile(path, true, stlFn, custom_header_length)) {
    //       return false;
    //   }
    let mesh = match read_stl_file_with_header_length(path, custom_header_length) {
        Ok(mesh) => mesh,
        Err(_) => return false,
    };
    // STL.cpp:26-29
    //   if (mesh.empty()) {
    //       return false;
    //   }
    if mesh.is_empty() {
        return false;
    }

    // STL.cpp:31-36
    //   std::string object_name;
    //   if (object_name_in == nullptr) {
    //       const char *last_slash = strrchr(path, DIR_SEPARATOR);
    //       object_name.assign((last_slash == nullptr) ? path : last_slash + 1);
    //   } else
    //      object_name.assign(object_name_in);
    let object_name: String = match object_name {
        None => {
            let path_str = path.to_string_lossy();
            match path_str.rfind(DIR_SEPARATOR) {
                None => path_str.to_string(),
                Some(pos) => path_str[pos + 1..].to_string(),
            }
        }
        Some(name) => name.to_string(),
    };

    // STL.cpp:38
    //   model->add_object(object_name.c_str(), path, std::move(mesh));
    //
    // The Rust `Model::add_object` takes a fully-built `ModelObject`. The C++
    // `Model::add_object(name, path, &&mesh)` overload (Model.cpp:485) also sets
    // `input_file`, builds a `ModelVolume` with a `source`, and forces the
    // extruder to 1 — bookkeeping the Rust `Model`/`ModelObject` do not yet
    // model. We faithfully set the object name and mesh.
    if crate::faithful_gate("STL_LOAD_ADD_OBJECT_PIN") {
        // STL_LOAD_ADD_OBJECT_PIN (on unless =0): Model::add_object(name, path, &&mesh)
        // (Model.cpp:603-622): one model part named after the object, the
        // object's and the volume's input file, the default extruder 1, no
        // instance until add_default_instances.
        let path_str = path.to_string_lossy();
        model.add_object_with_mesh(
            &object_name,
            &path_str,
            crate::model::ModelMesh::from_triangle_mesh(&mesh),
        );
        return true;
    }
    let object = ModelObject::new(object_name, mesh);
    model.add_object(object);

    // STL.cpp:39
    //   return true;
    true
}

// ---------------------------------------------------------------------------
// store_stl  (STL.cpp:42-62)
// ---------------------------------------------------------------------------

/// STL.cpp:42 — `bool store_stl(const char *path, TriangleMesh *mesh, bool binary)`.
pub fn store_stl(path: &Path, mesh: &TriangleMesh, binary: bool) -> bool {
    // STL.cpp:44-47
    //   if (binary)
    //       mesh->write_binary(path);
    //   else
    //       mesh->write_ascii(path);
    if binary {
        write_binary(mesh, path);
    } else {
        write_ascii(mesh, path);
    }
    // STL.cpp:48-49
    //   //FIXME returning false even if write failed.
    //   return true;
    true
}

/// STL.cpp:52 — `bool store_stl(const char *path, ModelObject *model_object, bool binary)`.
pub fn store_stl_model_object(path: &Path, model_object: &ModelObject, binary: bool) -> bool {
    // STL.cpp:54
    //   TriangleMesh mesh = model_object->mesh();
    let mesh = model_object.mesh.clone();
    // STL.cpp:55
    //   return store_stl(path, &mesh, binary);
    store_stl(path, &mesh, binary)
}

/// STL.cpp:58 — `bool store_stl(const char *path, Model *model, bool binary)`.
pub fn store_stl_model(path: &Path, model: &Model, binary: bool) -> bool {
    // STL.cpp:60
    //   TriangleMesh mesh = model->mesh();
    //
    // `Model::mesh()` (which merges all objects' meshes) is not yet ported; we
    // merge here, mirroring the merge semantics.
    let mesh = model_mesh(model);
    // STL.cpp:61
    //   return store_stl(path, &mesh, binary);
    store_stl(path, &mesh, binary)
}

// ---------------------------------------------------------------------------
// TriangleMesh::write_binary / write_ascii (TriangleMesh.cpp:223-231)
// ---------------------------------------------------------------------------
//
// These mirror `TriangleMesh::write_ascii`/`write_binary`, which call
// `its_write_stl_ascii`/`its_write_stl_binary(file, "", this->its)`. The Rust
// `TriangleMesh` wrapper stores vertices as `Point3F` (f64) and triangles as
// `Triangle`; we convert to the `indexed_triangle_set` representation
// (`StlVertex` = Vec3f, `StlTriangleVertexIndices` = Vec3i) those writers take,
// then forward with an empty label, exactly as the C++ members do.

/// TriangleMesh.cpp:228-231 — `mesh->write_binary(path)`.
fn write_binary(mesh: &TriangleMesh, path: &Path) -> bool {
    let (indices, vertices) = mesh_to_its(mesh);
    its_write_stl_binary(&path.to_string_lossy(), "", &indices, &vertices)
}

/// TriangleMesh.cpp:223-226 — `mesh->write_ascii(path)`.
fn write_ascii(mesh: &TriangleMesh, path: &Path) -> bool {
    let (indices, vertices) = mesh_to_its(mesh);
    its_write_stl_ascii(&path.to_string_lossy(), "", &indices, &vertices)
}

/// Convert the wrapper `TriangleMesh` into the `indexed_triangle_set`
/// representation (`stl_triangle_vertex_indices` + `stl_vertex`) consumed by
/// `its_write_stl_*`.
fn mesh_to_its(mesh: &TriangleMesh) -> (Vec<StlTriangleVertexIndices>, Vec<StlVertex>) {
    let vertices: Vec<StlVertex> = mesh
        .vertices()
        .iter()
        .map(|v| StlVertex::new(v.x() as f32, v.y() as f32, v.z() as f32))
        .collect();
    let indices: Vec<StlTriangleVertexIndices> = mesh
        .indices()
        .iter()
        .map(|t| {
            StlTriangleVertexIndices::new(
                t.indices[0] as i32,
                t.indices[1] as i32,
                t.indices[2] as i32,
            )
        })
        .collect();
    (indices, vertices)
}

/// Merge all objects' meshes, mirroring C++ `Model::mesh()` (a single combined
/// `TriangleMesh`). Vertex indices are offset per object.
fn model_mesh(model: &Model) -> TriangleMesh {
    let mut all_verts: Vec<Point3F> = Vec::new();
    let mut all_tris: Vec<Triangle> = Vec::new();
    for obj in &model.objects {
        let offset = all_verts.len() as u32;
        all_verts.extend_from_slice(obj.mesh.vertices());
        for tri in obj.mesh.indices() {
            all_tris.push(Triangle::new(
                tri.indices[0] + offset,
                tri.indices[1] + offset,
                tri.indices[2] + offset,
            ));
        }
    }
    TriangleMesh::from_parts(all_verts, all_tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit cube: 8 vertices, 12 facets. As a binary STL this is
    /// `80 + 4 + 12*50 = 684` bytes, comfortably above admesh's
    /// `STL_MIN_FILE_SIZE` (284), so the faithful binary/ASCII detection
    /// (stlinit.cpp:74-94) classifies and parses it as binary.
    fn cube_mesh() -> TriangleMesh {
        let verts = vec![
            Point3F::new(0.0, 0.0, 0.0),
            Point3F::new(1.0, 0.0, 0.0),
            Point3F::new(1.0, 1.0, 0.0),
            Point3F::new(0.0, 1.0, 0.0),
            Point3F::new(0.0, 0.0, 1.0),
            Point3F::new(1.0, 0.0, 1.0),
            Point3F::new(1.0, 1.0, 1.0),
            Point3F::new(0.0, 1.0, 1.0),
        ];
        let tris = vec![
            Triangle::new(0, 1, 2),
            Triangle::new(0, 2, 3),
            Triangle::new(4, 6, 5),
            Triangle::new(4, 7, 6),
            Triangle::new(0, 4, 5),
            Triangle::new(0, 5, 1),
            Triangle::new(1, 5, 6),
            Triangle::new(1, 6, 2),
            Triangle::new(2, 6, 7),
            Triangle::new(2, 7, 3),
            Triangle::new(3, 7, 4),
            Triangle::new(3, 4, 0),
        ];
        TriangleMesh::from_parts(verts, tris)
    }

    #[test]
    fn test_roundtrip_binary_stl() {
        let mesh = cube_mesh();

        let dir = std::env::temp_dir().join("test_stl_roundtrip");
        std::fs::create_dir_all(&dir).unwrap();
        let file_path = dir.join("test.stl");

        assert!(store_stl(&file_path, &mesh, true));
        let loaded = read_stl_file(&file_path).unwrap();
        assert_eq!(loaded.vertex_count(), 8);
        assert_eq!(loaded.indices().len(), 12);

        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn test_roundtrip_ascii_stl() {
        // admesh `stl_open_count_facets` requires a full 128-byte window past
        // the header before it will classify a file (stlinit.cpp:69), so use a
        // mesh large enough to exceed that threshold for both encodings.
        let mesh = cube_mesh();

        let dir = std::env::temp_dir().join("test_stl_ascii_roundtrip");
        std::fs::create_dir_all(&dir).unwrap();
        let file_path = dir.join("test_ascii.stl");

        assert!(store_stl(&file_path, &mesh, false));
        let loaded = read_stl_file(&file_path).unwrap();
        assert_eq!(loaded.vertex_count(), 8);
        assert_eq!(loaded.indices().len(), 12);

        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn test_load_stl_into_model() {
        // STL.cpp:17-40 — fills a Model with one object named after the file.
        let mesh = cube_mesh();

        let dir = std::env::temp_dir().join("test_stl_load_model");
        std::fs::create_dir_all(&dir).unwrap();
        let file_path = dir.join("part.stl");
        assert!(store_stl(&file_path, &mesh, true));

        let mut model = Model::new();
        assert!(load_stl(&file_path, &mut model, None, None, 80));
        assert_eq!(model.objects.len(), 1);
        // STL.cpp:33-34 — name from basename when object_name_in == nullptr.
        assert_eq!(model.objects[0].name, "part.stl");

        std::fs::remove_dir_all(&dir).ok();
    }
}
