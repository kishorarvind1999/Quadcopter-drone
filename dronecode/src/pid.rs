use alloc::format;
use tudelft_quadrupel::uart::send_bytes;

pub struct PID {
    kp: i32,
    ki: i32,
    kd: i32,
    last_error: i32,
    previous_error: i32,
}

impl PID {
    pub fn new(kp: f32, ki: f32, kd: f32) -> Self {
        let scale = 65536; // multiplying with 2^16 to store as an integer
        Self {
            kp: (kp * scale as f32) as i32,
            ki: (ki * scale as f32) as i32,
            kd: (kd * scale as f32) as i32,
            last_error: 0,
            previous_error: 0,
        }
    }

    pub fn pid_correction(&mut self, setpoint: i32, measured: i32) -> i32 {
        let current_err = setpoint - measured;

        // Compute PID terms - divide by 2^16 to get fractional part
        let p_term = self.kp * (current_err - self.last_error) / 65536;
        let i_term = self.ki * current_err / 65536;
        let d_term = self.kd * (current_err - 2 * self.last_error + self.previous_error) / 65536;

        // Compute final output
        let output = p_term + i_term + d_term;

        // Update error history
        self.previous_error = self.last_error;
        self.last_error = current_err;

        output
    }
}