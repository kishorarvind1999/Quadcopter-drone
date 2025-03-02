use alloc::format;
use tudelft_quadrupel::uart::send_bytes;

pub struct PID {
    pub kp: i16,        //proportional constant - current error
    pub ki: i16,        //integral constant - past error
    pub kd: i16,        //differential constant - future error
    pub last_error: i16,
    pub previous_error: i16,
}

impl PID {
    pub fn new(kp: i16, ki: i16, kd: i16) -> PID {
        const SCALE_2: i16 = 100; 
        PID {
            kp: (kp * SCALE_2) as i16,
            ki: (ki * SCALE_2) as i16,
            kd: (kd * SCALE_2) as i16,
            last_error: 0,
            previous_error: 0,
        }
    }
    pub fn pid_correction(&mut self, setpoint: i16, measured: i16) -> u16 {
        // const SCALE: f32 = 100.00;
        let current_err = setpoint - measured;
        //ΔuN = Kp(ek - ek-1) + Ki(ek) + Kd(ek - ek-1 + ek+2)
        let output = (self.kp*(current_err - self.last_error) +
            self.ki*(current_err) +
            self.kd*(current_err - self.last_error + self.previous_error))/100;
        //send_bytes(format!("Yaw correction: {}\n", output).as_bytes());

        //save errors for next iteration
        self.previous_error = self.last_error;
        self.last_error = current_err;

        // (output * SCALE) as u16
        output.max(0) as u16
    }
}