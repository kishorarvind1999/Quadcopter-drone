use tudelft_quadrupel::fixed::types::extra::U34;
use tudelft_quadrupel::fixed::FixedI64;
// use crate::comms::{send_bytes_serialized, Message};

/// Fixed-point number type with 34 fractional bits
pub type I64F34 = FixedI64<U34>;

/// PID controller with fixed-point arithmetic
pub struct Pid {
    pub kp: I64F34,                // Proportional gain
    pub ki: I64F34,                // Integral gain
    pub kd: I64F34,                // Derivative gain
    pub last_errors: [I64F34; 20], // Error history for derivative term
}

impl Pid {
    /// Creates new PID controller with given gains
    pub fn new(kp: i16, ki: i16, kd: i16) -> Self {
        Self {
            kp: I64F34::from_num(kp),
            ki: I64F34::from_num(ki),
            kd: I64F34::from_num(kd),
            last_errors: [I64F34::from_num(0.0); 20],
        }
    }

    /// Computes PID correction output
    pub fn pid_correction(&mut self, setpoint: I64F34, measured: I64F34, dt: I64F34) -> i32 {
        // Calculate current error
        let current_err = setpoint - measured;

        // Compute PID terms
        let p_term = self.kp * current_err;
        let d_term = self.kd * (current_err - self.last_errors[0]);
        let i_term = self.ki
            * self
                .last_errors
                .iter()
                .fold(I64F34::ZERO, |acc, &err| acc + err)
            * I64F34::from_num(dt)
            / I64F34::from_num(20);

        // Sum all terms for final output
        let output = p_term + i_term + d_term;

        // send_bytes_serialized(format!("dterm: {}\t iterm: {}\n", d_term, i_term).as_bytes());

        // Update error history (shift array)
        for i in (1..20).rev() {
            self.last_errors[i] = self.last_errors[i - 1];
        }
        self.last_errors[0] = current_err; // Store current error

        output.to_num()
    }
}
