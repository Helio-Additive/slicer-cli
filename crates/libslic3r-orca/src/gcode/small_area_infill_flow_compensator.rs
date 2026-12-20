//! OrcaSlicer's `GCode/SmallAreaInfillFlowCompensator.cpp`: modify the flow of extrusion lines inversely
//! proportional to the length of the extrusion line. When infill lines get shorter the flow rate will automatically be
//! reduced to mitigate the effect of small infill areas being over-extruded.

use libslic3r_snapmaker::c_str::stod;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::print_config::config_def::DynamicPrintConfig;

/// SmallAreaInfillFlowCompensator.cpp:26-29
fn nearly_equal(a: f64, b: f64) -> bool {
    a.next_down() <= b && a.next_up() >= b
}

/// deps_src/spline/spline.h `class tk::spline`, of the type `cspline` with a zero second derivative at both ends.
struct Spline {
    m_x: Vec<f64>,
    m_y: Vec<f64>,
    m_b: Vec<f64>,
    m_c: Vec<f64>,
    m_d: Vec<f64>,
    m_c0: f64,
}

impl Spline {
    /// spline.h `void spline::set_points(x, y, cspline)`
    fn new(x: &[f64], y: &[f64]) -> Self {
        let n = x.len();
        // setting up the matrix and right hand side of the equation system for the parameters b[]
        let mut a = BandMatrix::new(n);
        let mut rhs = vec![0.0; n];
        for i in 1..n - 1 {
            *a.at(i, i - 1) = 1.0 / 3.0 * (x[i] - x[i - 1]);
            *a.at(i, i) = 2.0 / 3.0 * (x[i + 1] - x[i - 1]);
            *a.at(i, i + 1) = 1.0 / 3.0 * (x[i + 1] - x[i]);
            rhs[i] = (y[i + 1] - y[i]) / (x[i + 1] - x[i]) - (y[i] - y[i - 1]) / (x[i] - x[i - 1]);
        }
        // boundary conditions: 2*c[0] = f'' and 2*c[n-1] = f''
        *a.at(0, 0) = 2.0;
        *a.at(0, 1) = 0.0;
        *a.at(n - 1, n - 1) = 2.0;
        *a.at(n - 1, n - 2) = 0.0;

        // solve the equation system to obtain the parameters c[]
        let m_c = a.lu_solve(&rhs);

        // calculate parameters b[] and d[] based on c[]
        let mut m_d = vec![0.0; n];
        let mut m_b = vec![0.0; n];
        for i in 0..n - 1 {
            m_d[i] = 1.0 / 3.0 * (m_c[i + 1] - m_c[i]) / (x[i + 1] - x[i]);
            m_b[i] = (-(1.0 / 3.0 * (2.0 * m_c[i] + m_c[i + 1]))).mul_add(x[i + 1] - x[i], (y[i + 1] - y[i]) / (x[i + 1] - x[i]));
        }
        // for the right extrapolation coefficients (zero cubic term)
        let h = x[n - 1] - x[n - 2];
        m_b[n - 1] = (3.0 * m_d[n - 2] * h).mul_add(h, 2.0 * m_c[n - 2] * h) + m_b[n - 2];
        let m_c0 = m_c[0];
        Spline { m_x: x.to_vec(), m_y: y.to_vec(), m_b, m_c, m_d, m_c0 }
    }

    /// spline.h `double spline::operator() (double x) const`
    fn eval(&self, x: f64) -> f64 {
        // polynomial evaluation using Horner's scheme
        let n = self.m_x.len();
        let idx = self.m_x.partition_point(|v| *v <= x).saturating_sub(1);
        let h = x - self.m_x[idx];
        if x < self.m_x[0] {
            // extrapolation to the left
            self.m_c0.mul_add(h, self.m_b[0]).mul_add(h, self.m_y[0])
        } else if x > self.m_x[n - 1] {
            // extrapolation to the right
            self.m_c[n - 1].mul_add(h, self.m_b[n - 1]).mul_add(h, self.m_y[n - 1])
        } else {
            // interpolation
            self.m_d[idx].mul_add(h, self.m_c[idx]).mul_add(h, self.m_b[idx]).mul_add(h, self.m_y[idx])
        }
    }
}

/// spline.h `class band_matrix` with one band above and one below the diagonal.
struct BandMatrix {
    m_upper: [Vec<f64>; 2],
    m_lower: [Vec<f64>; 2],
}

impl BandMatrix {
    fn new(dim: usize) -> Self {
        let band = || vec![0.0; dim];
        BandMatrix { m_upper: [band(), band()], m_lower: [band(), band()] }
    }

    fn dim(&self) -> usize {
        self.m_upper[0].len()
    }

    fn at(&mut self, i: usize, j: usize) -> &mut f64 {
        if j >= i {
            &mut self.m_upper[j - i][i]
        } else {
            &mut self.m_lower[i - j][i]
        }
    }

    fn get(&self, i: usize, j: usize) -> f64 {
        if j >= i {
            self.m_upper[j - i][i]
        } else {
            self.m_lower[i - j][i]
        }
    }

    /// LR-Decomposition of a band matrix
    fn lu_decompose(&mut self) {
        let dim = self.dim();
        // preconditioning
        // normalize column i so that a_ii=1
        for i in 0..dim {
            let diag = 1.0 / self.get(i, i);
            self.m_lower[0][i] = diag;
            for j in i.saturating_sub(1)..=(dim - 1).min(i + 1) {
                *self.at(i, j) *= diag;
            }
            *self.at(i, i) = 1.0; // prevents rounding errors
        }

        // Gauss LR-Decomposition
        for k in 0..dim {
            for i in k + 1..=(dim - 1).min(k + 1) {
                let x = -self.get(i, k) / self.get(k, k);
                *self.at(i, k) = -x; // assembly part of L
                for j in k + 1..=(dim - 1).min(k + 1) {
                    // assembly part of R
                    let value = x.mul_add(self.get(k, j), self.get(i, j));
                    *self.at(i, j) = value;
                }
            }
        }
    }

    /// solves Ly=b, then Rx=y
    fn lu_solve(&mut self, b: &[f64]) -> Vec<f64> {
        self.lu_decompose();
        let dim = self.dim();
        let mut y = vec![0.0; dim];
        for i in 0..dim {
            let mut sum = 0.0;
            for j in i.saturating_sub(1)..i {
                sum = self.get(i, j).mul_add(y[j], sum);
            }
            y[i] = b[i].mul_add(self.m_lower[0][i], -sum);
        }
        let mut x = vec![0.0; dim];
        for i in (0..dim).rev() {
            let mut sum = 0.0;
            for j in i + 1..=(dim - 1).min(i + 1) {
                sum = self.get(i, j).mul_add(x[j], sum);
            }
            x[i] = (y[i] - sum) / self.get(i, i);
        }
        x
    }
}

/// SmallAreaInfillFlowCompensator.hpp:14-35
pub struct SmallAreaInfillFlowCompensator {
    max_modified_length: f64,
    flow_model: Option<Spline>,
}

impl SmallAreaInfillFlowCompensator {
    /// SmallAreaInfillFlowCompensator.cpp:31-87
    pub fn new(config: &DynamicPrintConfig) -> Self {
        match Self::parse_model(config.strings("small_area_infill_flow_compensation_model")) {
            Ok((lengths, comps)) => SmallAreaInfillFlowCompensator {
                max_modified_length: lengths.last().copied().unwrap_or(0.0),
                // FIDELITY-NOTE: the spline of the C++ reads outside of its points when there are fewer than two.
                flow_model: (lengths.len() > 1).then(|| Spline::new(&lengths, &comps)),
            },
            Err(e) => {
                eprintln!("Error parsing small area infill compensation model: {e}");
                SmallAreaInfillFlowCompensator { max_modified_length: 0.0, flow_model: None }
            }
        }
    }

    fn parse_model(lines: &[String]) -> Result<(Vec<f64>, Vec<f64>), String> {
        let mut lengths: Vec<f64> = Vec::new();
        let mut comps: Vec<f64> = Vec::new();
        for line in lines {
            let mut values = line.split(',');
            let Some(value) = values.next().map(str::trim).filter(|value| !value.is_empty()) else { continue };
            let error = || format!("Error parsing data point in small area infill compensation model:{line}\n");
            let length = stod(value).ok_or_else(error)?;
            // std::getline() gives no line when nothing follows the comma.
            if let Some(value) = values.next().filter(|_| !line.ends_with(',') || line.matches(',').count() > 1) {
                lengths.push(length);
                comps.push(stod(value).ok_or_else(error)?);
            }
        }

        for (i, &length) in lengths.iter().enumerate() {
            if i == 0 {
                if !nearly_equal(length, 0.0) {
                    return Err("First extrusion length for small area infill compensation model must be 0".to_string());
                }
            } else {
                if nearly_equal(length, 0.0) {
                    return Err("Only the first extrusion length for small area infill compensation model can be 0".to_string());
                }
                if length <= lengths[i - 1] {
                    return Err("Extrusion lengths for subsequent points must be increasing".to_string());
                }
            }
        }

        if comps.last().is_some_and(|last| !nearly_equal(*last, 1.0)) {
            return Err("Final compensation factor for small area infill flow compensation model must be 1.0".to_string());
        }
        Ok((lengths, comps))
    }

    /// SmallAreaInfillFlowCompensator.cpp:91-101
    fn flow_comp_model(&self, line_length: f64) -> f64 {
        let Some(flow_model) = &self.flow_model else { return 1.0 };
        if line_length == 0.0 || line_length > self.max_modified_length {
            return 1.0;
        }
        flow_model.eval(line_length)
    }

    /// SmallAreaInfillFlowCompensator.cpp:103-111
    pub fn modify_flow(&self, line_length: f64, d_e: f64, role: ExtrusionRole) -> f64 {
        if self.flow_model.is_some() && matches!(role, ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface) {
            return d_e * self.flow_comp_model(line_length);
        }
        d_e
    }
}
