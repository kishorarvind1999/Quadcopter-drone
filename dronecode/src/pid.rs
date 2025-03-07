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

    pub fn pid_correction(&mut self, setpoint: f32, measured: f32) -> i32 {
        let scale = 65536; // dividing with 2^16 to get the fractional part
        let dt = 10; //assume the loop runs every 10ms

        let current_err_f32 = setpoint - measured;

        //convert to fixed point
        let setpoint = (setpoint * scale as f32) as i32;
        let measured = (measured * scale as f32) as i32;

        let current_err = setpoint - measured;

        // Compute PID terms - divide by 2^16 to get fractional part
        // let p_term = self.kp * (current_err - self.last_error);
        // let i_term = self.ki * current_err;
        // let d_term = self.kd * (current_err - 2 * self.last_error + self.previous_error);

        let p_term = self.kp * current_err;
        let d_term = self.kd * ((current_err - self.last_error)/dt);
        let i_term = self.ki * ((current_err + self.last_error + self.previous_error)/3) * dt;

        // Compute final output
        let output = (p_term + i_term + d_term)/scale;

        send_bytes(format!("Current error: {}\t Output: {}\n", current_err_f32, output).as_bytes());

        // Update error history
        self.previous_error = self.last_error;
        self.last_error = current_err;

        output
    }
}