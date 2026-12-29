//! MarchingSquares.hpp. The rings around the parts of a raster whose values are greater than a threshold. A grid of cells
//! is laid over the raster, one cell wider on every side; a line leaves a cell through the edge whose first corner is unset
//! and whose second corner is set.

/// MarchingSquares.hpp:95-119 `struct Coord`: a place in the grid or in the raster.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Coord {
    pub r: i64,
    pub c: i64,
}

impl Coord {
    pub fn new(r: i64, c: i64) -> Self {
        Self { r, c }
    }
}

/// MarchingSquares.hpp:124 `using Ring`
pub type Ring = Vec<Coord>;

/// MarchingSquares.hpp:134-147 `struct _RasterTraits`
pub trait Raster {
    fn get(&self, row: i64, col: i64) -> f32;
    fn rows(&self) -> i64;
    fn cols(&self) -> i64;
}

// MarchingSquares.hpp:192-201 `enum class Dir`
const NONE: u8 = 0b0000;
/// exit through a-b edge
const LEFT: u8 = 0b0001;
/// exit through b-c edge
const DOWN: u8 = 0b0010;
/// exit through c-d edge
const RIGHT: u8 = 0b0100;
const LEFTRIGHT: u8 = LEFT | RIGHT;
/// exit through d-a edge
const UP: u8 = 0b1000;
const UPDOWN: u8 = UP | DOWN;
const ALL: u8 = 0b1111;

/// MarchingSquares.hpp:208-217 `NEXT_CCW`: the directions of a cell from its corners, bit 0 the top left one, bit 1 the top
/// right one, bit 2 the bottom left one and bit 3 the bottom right one.
const fn next_ccw(cbda: u32) -> u8 {
    let dcba = (cbda & 0b0001) | ((cbda >> 1) & 0b0110) | ((cbda << 2) & 0b1000);
    let adcb = (dcba >> 1) | ((dcba << 3) & 0b1000);
    (!dcba & adcb) as u8
}

/// MarchingSquares.hpp:220-228
fn step(crd: &mut Coord, d: u8, n: i64) {
    match d {
        LEFT => crd.c -= n,
        DOWN => crd.r += n,
        RIGHT => crd.c += n,
        UP => crd.r -= n,
        _ => {}
    }
}

/// MarchingSquares.hpp:230-627 `class Grid`. The tags and directions are kept one to an element here and packed there.
struct Grid<'a, R: Raster> {
    rst: &'a R,
    window: Coord,
    rastsize: Coord,
    gridsize: Coord,
    gridlen: usize,
    tags: Vec<bool>,
    dirs: Vec<u8>,
}

impl<'a, R: Raster> Grid<'a, R> {
    fn new(rst: &'a R, window: Coord) -> Self {
        let rastsize = Coord::new(rst.rows(), rst.cols());
        let gridsize = Coord::new(2 + rastsize.r / window.r, 2 + rastsize.c / window.c);
        Self { rst, window, rastsize, gridsize, gridlen: (gridsize.r * gridsize.c) as usize, tags: Vec::new(), dirs: Vec::new() }
    }

    /// Convert a grid coordinate point into raster coordinates.
    fn rastercoord(&self, crd: Coord) -> Coord {
        // Note the -1 offset for the grid border around the raster area.
        Coord::new((crd.r - 1) * self.window.r, (crd.c - 1) * self.window.c)
    }

    /// Test if a raster coordinate point is within the raster area.
    fn is_within(&self, crd: Coord) -> bool {
        crd.r >= 0 && crd.r < self.rastsize.r && crd.c >= 0 && crd.c < self.rastsize.c
    }

    /// Get a cell coordinate from a sequential grid index.
    fn coord(&self, i: usize) -> Coord {
        Coord::new(i as i64 / self.gridsize.c, i as i64 % self.gridsize.c)
    }

    /// Step a sequential grid index in a direction.
    fn stepidx(&self, idx: usize, d: u8) -> usize {
        match d {
            LEFT => idx - 1,
            DOWN => idx + self.gridsize.c as usize,
            RIGHT => idx + 1,
            UP => idx - self.gridsize.c as usize,
            _ => idx,
        }
    }

    /// MarchingSquares.hpp:527-541: go through the cells getting their tags and dirs.
    fn tag_grid(&mut self, isoval: f32) {
        self.tags = (0..self.gridlen)
            .map(|idx| {
                let rcrd = self.rastercoord(self.coord(idx));
                self.is_within(rcrd) && self.rst.get(rcrd.r, rcrd.c) > isoval
            })
            .collect();
        let tag = |idx: usize| self.tags.get(idx).copied().unwrap_or(false) as u32;
        let row = self.gridsize.c as usize;
        self.dirs = (0..self.gridlen).map(|idx| next_ccw(tag(idx) | tag(idx + 1) << 1 | tag(idx + row) << 2 | tag(idx + row + 1) << 3)).collect();
    }

    /// MarchingSquares.hpp:344-367: search for a new starting square.
    fn search_start_cell(&self, gidx: usize) -> usize {
        self.dirs[gidx..].iter().position(|&dirs| dirs != NONE).map_or(self.gridlen, |offset| gidx + offset)
    }

    /// MarchingSquares.hpp:370-393: get the next direction for a cell index after the prev direction.
    fn next_dir(&self, idx: usize, prev: u8) -> u8 {
        // Treat ambiguous cases as two separate regions in one square. If
        // there are two possible next directions, pick based on the prev
        // direction. If prev=all we are starting a new line so pick the one
        // that leads "forwards" (right or down) in the search.
        match self.dirs[idx] {
            // We must be coming from up, down, or starting a new line.
            LEFTRIGHT => {
                if prev == UP {
                    LEFT
                } else {
                    RIGHT
                }
            }
            // We must be coming from left, right, or starting a new line.
            UPDOWN => {
                if prev == RIGHT {
                    UP
                } else {
                    DOWN
                }
            }
            next => next,
        }
    }

    /// MarchingSquares.hpp:547-577: scan for the rings on the tagged grid. Each ring vertex stores the sequential cell index
    /// in `r` and the next direction in `c`.
    fn scan_rings(&mut self) -> Vec<Ring> {
        let mut rings = Vec::new();
        let mut startidx = 0;
        loop {
            startidx = self.search_start_cell(startidx);
            if startidx >= self.gridlen {
                return rings;
            }
            let mut ring = Ring::new();
            let mut idx = startidx;
            let mut next = self.next_dir(idx, ALL);
            loop {
                // We should never touch a cell with no remaining directions
                // until we get back to the start cell.
                debug_assert!(next != NONE);
                ring.push(Coord::new(idx as i64, next as i64));
                self.dirs[idx] &= !next;
                idx = self.stepidx(idx, next);
                next = self.next_dir(idx, next);
                if idx == startidx {
                    break;
                }
            }
            if ring.len() > 1 {
                rings.push(ring);
            }
        }
    }

    /// MarchingSquares.hpp:471-501: the two ends of the edge of a ring vertex in raster coordinates and the direction from
    /// the first to the second, which is one step behind the edge.
    fn edge(&self, ringvertex: Coord) -> (Coord, Coord, u8) {
        let tl = self.rastercoord(self.coord(ringvertex.r as usize));
        let bl = Coord::new(tl.r + self.window.r, tl.c);
        let br = Coord::new(tl.r + self.window.r, tl.c + self.window.c);
        let tr = Coord::new(tl.r, tl.c + self.window.c);
        let (mut from, mut to, dir) = match ringvertex.c as u8 {
            LEFT => (tl, bl, DOWN),
            DOWN => (bl, br, RIGHT),
            RIGHT => (br, tr, UP),
            _ => (tr, tl, LEFT),
        };
        step(&mut to, dir, 1);
        from.r = from.r.clamp(0, self.rastsize.r - 1);
        from.c = from.c.clamp(0, self.rastsize.c - 1);
        to.r = to.r.clamp(0, self.rastsize.r);
        to.c = to.c.clamp(0, self.rastsize.c);
        (from, to, dir)
    }

    /// MarchingSquares.hpp:503-518
    fn interpolate_edge(&self, ecrd: &mut Coord, isoval: f32) {
        let (from, to, dir) = self.edge(*ecrd);
        // std::lower_bound(e.from, e.to, isoval)
        let mut first = from;
        let mut len = match dir {
            DOWN => to.r - from.r,
            RIGHT => to.c - from.c,
            UP => from.r - to.r,
            _ => from.c - to.c,
        };
        while len > 0 {
            let half = len / 2;
            let mut middle = first;
            step(&mut middle, dir, half);
            if self.rst.get(middle.r, middle.c) < isoval {
                step(&mut middle, dir, 1);
                first = middle;
                len -= half + 1;
            } else {
                len = half;
            }
        }
        *ecrd = first;
        // Shift bottom and right side points "out" by one to account for
        // raster pixel width. Note "dir" is the direction of interpolation
        // along the cell edge, not the next move direction.
        if dir == UP {
            ecrd.r += 1;
        } else if dir == LEFT {
            ecrd.c += 1;
        }
    }
}

/// MarchingSquares.hpp:629-651 `execute_with_policy` with a window of `window` by `window`
pub fn execute<R: Raster>(raster: &R, isoval: f32, window: i64) -> Vec<Ring> {
    if raster.rows() == 0 || raster.cols() == 0 {
        return Vec::new();
    }
    let mut grid = Grid::new(raster, Coord::new(window, window));
    grid.tag_grid(isoval);
    let mut rings = grid.scan_rings();
    for ring in &mut rings {
        for e in ring {
            grid.interpolate_edge(e, isoval);
        }
    }
    rings
}
