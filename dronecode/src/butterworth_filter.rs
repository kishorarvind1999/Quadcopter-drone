use crate::pid::I64F34;

/// First-order Butterworth low-pass filter implementation
#[derive(Debug, Clone, Copy)]
pub struct ButterWorthFilter {
    pub y_prev: I64F34,
    pub x_prev: I64F34,
    pub n: I64F34,
}

impl ButterWorthFilter {
    /// Creates a new Butterworth filter with given coefficient N
    /// Larger N values result in stronger filtering (more smoothing)
    pub fn new(n: I64F34) -> Self {
        Self {
            y_prev: I64F34::from_num(0),  // Initialize previous output to 0
            x_prev: I64F34::from_num(0),  // Initialize previous input to 0
            n,                            // Set filter coefficient
        }
    }

    /// Applies the Butterworth filter to input x using fixed-point arithmetic
    /// Implements the difference equation:
    /// y[n] = (N-1)/N * y[n-1] + 1/(2N) * x[n] + 1/(2N) * x[n-1]
    pub fn apply_fixedpoint(&mut self, x: I64F34) -> I64F34 {
        // Calculate current output using filter equation
        let y_curr = (self.n - I64F34::from_num(1)) / self.n * self.y_prev +
            I64F34::from_num(1) / (I64F34::from_num(2) * self.n) * x +
            I64F34::from_num(1) / (I64F34::from_num(2) * self.n) * self.x_prev;

        // Update state for next iteration
        self.y_prev = y_curr;  // Store current output as previous
        self.x_prev = x;       // Store current input as previous

        y_curr  // Return filtered value
    }
}