use alloc::format;
use tudelft_quadrupel::uart::send_bytes;

pub struct PID {
    pub kp: f32,        //proportional constant - current error
    pub ki: f32,        //integral constant - past error
    pub kd: f32,        //differential constant - future error
    pub last_error: f32,
    pub previous_error: f32,
}

impl PID {
    pub fn new(kp: f32, ki: f32, kd: f32) -> PID {
        PID {
            kp,
            ki,
            kd,
            last_error: 0.0,
            previous_error: 0.0,
        }
    }
    pub fn pid_correction(&mut self, setpoint: f32, measured: f32) -> u16 {
        const SCALE: f32 = 100.00;
        let current_err = setpoint - measured;
        //ΔuN = Kp(ek - ek-1) + Ki(ek) + Kd(ek - ek-1 + ek+2)
        let output = self.kp*(current_err - self.last_error) +
            self.ki*(current_err) +
            self.kd*(current_err - self.last_error + self.previous_error);
        //send_bytes(format!("Yaw correction: {}\n", output).as_bytes());

        //save errors for next iteration
        self.previous_error = self.last_error;
        self.last_error = current_err;

        (output * SCALE) as u16
    }
}