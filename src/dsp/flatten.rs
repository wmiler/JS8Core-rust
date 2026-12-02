//! Port of: `include/js8core/dsp/flatten.hpp` + `src/dsp/flatten.cpp` (uses `nalgebra`)

use std::f64::consts::PI;

use nalgebra::{DMatrix, DVector};

const FIT_ORDER: usize = 5;
const TERM_COUNT: usize = FIT_ORDER + 1;
const SAMPLE_PERCENT: usize = 10;
const NODE_COUNT: usize = TERM_COUNT / 2;

const _: () = {
    assert!(FIT_ORDER % 2 == 1);
    assert!(SAMPLE_PERCENT <= 100);
};

fn chebyshev_nodes() -> [f64; NODE_COUNT] {
    let mut nodes = [0.0f64; NODE_COUNT];
    for (i, node) in nodes.iter_mut().enumerate() {
        let angle = PI * (2.0 * (i as f64) + 1.0) / (2.0 * (NODE_COUNT as f64));
        *node = angle.cos();
    }
    nodes
}

#[derive(Debug, Clone)]
struct FlattenImpl {
    capacity: usize,
    nodes: [f64; NODE_COUNT],
    samples: Vec<f32>,
    baseline: Vec<f32>,
    design: DMatrix<f64>,
    target: DVector<f64>,
}

impl FlattenImpl {
    fn new(length: usize) -> Self {
        let mut inner = Self {
            capacity: 0,
            nodes: chebyshev_nodes(),
            samples: Vec::new(),
            baseline: Vec::new(),
            design: DMatrix::zeros(0, TERM_COUNT),
            target: DVector::zeros(0),
        };
        inner.resize(length);
        inner
    }

    fn resize(&mut self, length: usize) {
        self.capacity = length;
        self.samples.resize(length, 0.0);
        self.baseline.resize(length, 0.0);
        self.design = DMatrix::zeros(length, TERM_COUNT);
        self.target = DVector::zeros(length);
    }

    fn process(&mut self, data: &mut [f32]) {
        let length = data.len();
        if length != self.capacity {
            self.resize(length);
        }
        if length == 0 {
            return;
        }

        // Rotate the input by the sampling offset so the fit sees a uniformly
        // distributed subset of the spectrum.
        let offset = length * SAMPLE_PERCENT / 100;
        for (i, sample) in self.samples.iter_mut().enumerate() {
            let source = if offset + i >= length {
                offset + i - length
            } else {
                offset + i
            };
            *sample = data[source];
        }

        // Build the Vandermonde design matrix at Chebyshev node positions.
        // Build the normalized Vandermonde design matrix at Chebyshev node positions.
        let span = (length.saturating_sub(1)).max(1) as f64;
        for row in 0..length {
            let node_index = row * NODE_COUNT / length;
            let norm_pos = 0.5 * (self.nodes[node_index] + 1.0);
            let mut power = 1.0f64;
            for term in 0..TERM_COUNT {
                self.design[(row, term)] = power;
                power *= norm_pos;
            }
        }

        for (i, &val) in self.samples.iter().enumerate() {
            self.target[i] = f64::from(val);
        }

        // Solve rank-deficient rectangular least-squares via SVD pseudoinverse
        // (matches Eigen::colPivHouseholderQr().solve() when 3 Chebyshev nodes fit 6 terms)
        let Ok(pinv) = self.design.clone().svd(true, true).pseudo_inverse(1e-12) else {
            return;
        };
        let coefficients = pinv * &self.target;

        // Evaluate the fitted polynomial over the normalized span [0.0, 1.0].
        for (i, base_val) in self.baseline.iter_mut().enumerate() {
            let norm_x = (i as f64) / span;
            let mut value = 0.0f64;
            let mut power = 1.0f64;
            for term in 0..TERM_COUNT {
                value += coefficients[term] * power;
                power *= norm_x;
            }
            *base_val = value as f32;
        }

        // Three-point moving average smooths the baseline.
        for i in 1..length.saturating_sub(1) {
            self.baseline[i] =
                (self.baseline[i - 1] + self.baseline[i] + self.baseline[i + 1]) / 3.0;
        }

        for (d, &b) in data.iter_mut().zip(self.baseline.iter()) {
            *d -= b;
        }
    }
}

/// Non-reentrant spectrum flattener; reuse serially.
/// Removes a slowly varying spectral baseline from dB spectrum bins.
#[derive(Debug, Clone, Default)]
pub struct Flatten {
    inner: Option<Box<FlattenImpl>>,
}

impl Flatten {
    pub fn new(enabled: bool) -> Self {
        Self {
            inner: enabled.then(|| Box::new(FlattenImpl::new(0))),
        }
    }

    pub fn set_enabled(&mut self, enabled: bool) {
        if enabled && self.inner.is_none() {
            self.inner = Some(Box::new(FlattenImpl::new(0)));
        } else if !enabled {
            self.inner = None;
        }
    }

    pub fn is_live(&self) -> bool {
        self.inner.is_some()
    }

    pub fn process(&mut self, data: &mut [f32]) {
        if let Some(inner) = &mut self.inner {
            inner.process(data);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disabled_flattener_leaves_data_unchanged() {
        let mut flat = Flatten::new(false);
        assert!(!flat.is_live());

        let mut spectrum = vec![10.0, 20.0, 30.0, 40.0];
        flat.process(&mut spectrum);
        assert_eq!(spectrum, vec![10.0, 20.0, 30.0, 40.0]);
    }

    #[test]
    fn enabled_flattener_removes_constant_dc_baseline() {
        let mut flat = Flatten::new(true);
        assert!(flat.is_live());

        let mut spectrum = vec![42.0f32; 64];
        flat.process(&mut spectrum);

        for bin in spectrum {
            assert!(
                bin.abs() < 0.1,
                "expected ~0 dB after flattening, got {bin}"
            );
        }
    }
}
