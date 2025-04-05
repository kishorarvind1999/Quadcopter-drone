use crate::pid::I64F34;

#[derive(Debug, Clone, Copy)]
pub struct ButterWorthFilter {
    // pub y_prev: f32,
    // pub x_prev: f32,
    // pub n: f32,
    pub y_prev: I64F34,
    pub x_prev: I64F34,
    pub n: I64F34,
}

impl ButterWorthFilter {
    // n terms filter
    pub fn new(n: I64F34) -> Self {
        Self {
            y_prev: I64F34::from_num(0),
            x_prev: I64F34::from_num(0),
            n,
        }
    }

    // pub fn set_n(&mut self, n: I64F34) {
    //     self.n = n;
    // }

    // pub fn apply(&mut self, x: f32) -> f32 {
    //     // y[n] = (N-1)/N y[n-1] + 1/2N x[n] + 1/2N x[n-1]
    //     let y_curr = (self.n - 1.0) / self.n * self.y_prev +
    //                  1.0 / (2.0 * self.n) * x +
    //                  1.0 / (2.0 * self.n) * self.x_prev;
    //
    //     // Update the previous output and input values
    //     self.y_prev = y_curr;
    //     self.x_prev = x;
    //
    //     y_curr
    // }

    pub fn apply_fixedpoint(&mut self, x: I64F34) -> I64F34 {
        // y[n] = (N-1)/N y[n-1] + 1/2N x[n] + 1/2N x[n-1]
        let y_curr = (self.n - I64F34::from_num(1)) / self.n * self.y_prev +
            I64F34::from_num(1) / (I64F34::from_num(2) * self.n) * x +
            I64F34::from_num(1) / (I64F34::from_num(2) * self.n) * self.x_prev;

        // Update the previous output and input values
        self.y_prev = y_curr;
        self.x_prev = x;

        y_curr
    }
}