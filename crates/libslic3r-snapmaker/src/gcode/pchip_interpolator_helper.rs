//! Snapmaker Orca's `GCode/PchipInterpolatorHelper.cpp`: piecewise cubic Hermite interpolation.

/// PchipInterpolatorHelper.hpp `class PchipInterpolatorHelper`
#[derive(Clone)]
pub struct PchipInterpolatorHelper {
    x: Vec<f64>,
    y: Vec<f64>,
    h: Vec<f64>,
    delta: Vec<f64>,
    d: Vec<f64>,
}

impl PchipInterpolatorHelper {
    /// PchipInterpolatorHelper.cpp `setData()`: nothing where the C++ throws.
    pub fn new(x: &[f64], y: &[f64]) -> Option<Self> {
        if x.len() != y.len() || x.len() < 2 {
            return None;
        }
        let mut data: Vec<(f64, f64)> = x.iter().copied().zip(y.iter().copied()).collect();
        data.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let (x, y) = data.into_iter().unzip();
        let mut this = PchipInterpolatorHelper { x, y, h: Vec::new(), delta: Vec::new(), d: Vec::new() };
        this.compute_pchip();
        Some(this)
    }

    /// PchipInterpolatorHelper.cpp `computePCHIP()`
    fn compute_pchip(&mut self) {
        let n = self.x.len() - 1;
        self.h = (0..n).map(|i| self.x[i + 1] - self.x[i]).collect();
        self.delta = (0..n).map(|i| (self.y[i + 1] - self.y[i]) / self.h[i]).collect();
        self.d = vec![0.0; n + 1];
        self.d[0] = self.delta[0];
        self.d[n] = self.delta[n - 1];
        for i in 1..n {
            if self.delta[i - 1] * self.delta[i] > 0.0 {
                let w1 = 2.0 * self.h[i] + self.h[i - 1];
                let w2 = 2.0_f64.mul_add(self.h[i - 1], self.h[i]);
                self.d[i] = (w1 + w2) / (w1 / self.delta[i - 1] + w2 / self.delta[i]);
            }
        }
    }

    /// PchipInterpolatorHelper.cpp `interpolate()`
    pub fn interpolate(&self, xi: f64) -> f64 {
        let last = self.x.len() - 1;
        if xi <= self.x[0] {
            return self.y[0];
        }
        if xi >= self.x[last] {
            return self.y[last];
        }

        let i = self.x.partition_point(|x| *x < xi) - 1;

        let h_i = self.h[i];
        let t = (xi - self.x[i]) / h_i;
        let t2 = t * t;
        let t3 = t2 * t;

        let h00 = 2.0_f64.mul_add(t3, -(3.0 * t2)) + 1.0;
        let h10 = t3 - 2.0 * t2 + t;
        let h01 = (-2.0_f64).mul_add(t3, 3.0 * t2);
        let h11 = t3 - t2;

        let sum = h00.mul_add(self.y[i], h10 * h_i * self.d[i]);
        let sum = h01.mul_add(self.y[i + 1], sum);
        (h11 * h_i).mul_add(self.d[i + 1], sum)
    }
}
