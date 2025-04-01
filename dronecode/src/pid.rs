use alloc::format;
use tudelft_quadrupel::fixed::types::extra::U34;
use tudelft_quadrupel::fixed::FixedI64;
use tudelft_quadrupel::time::Instant;

use crate::comms::{send_bytes_serialized, Message};

pub type I64F34 = FixedI64<U34>;

pub struct PID {
    pub kp: I64F34, // Proportional gain
    pub ki: I64F34, // Integral gain
    pub kd: I64F34, // Derivative gain
    // pub last_error: I64F34,
    // pub last2: I64F34,
    // pub last3: I64F34,
    // pub last4: I64F34,
    // pub last5: I64F34,
    // pub last6: I64F34,
    pub last_errors: [I64F34; 20]
}

impl PID {
    pub fn new(kp: i16, ki: i16, kd: i16) -> Self {
        let scale = 65536; // multiplying with 2^16 to store as an integer
        Self {
            kp: I64F34::from_num(kp),
            ki: I64F34::from_num(ki),
            kd: I64F34::from_num(kd),
            // last_error: I64F34::from_num(0.0),
            // last2: I64F34::from_num(0.0),
            // last3: I64F34::from_num(0.0),
            // last4: I64F34::from_num(0.0),
            // last5: I64F34::from_num(0.0),
            // last6: I64F34::from_num(0.0),
            last_errors: [I64F34::from_num(0.0); 20]
        }
    }

    pub fn pid_correction(&mut self, setpoint: I64F34, measured: I64F34, dt: I64F34) -> i32 {
        // let scale = 65536; // dividing with 2^16 to get the fractional part
        // let dt = 10; //assume the loop runs every 10ms


        //convert to fixed point
        // let setpoint = I64F34::from_num(setpoint);
        // let measured = I64F34::from_num(measured);

        let current_err = setpoint - measured;

        // Compute PID terms - divide by 2^16 to get fractional part
        // let p_term = self.kp * (current_err - self.last_error);
        // let i_term = self.ki * current_err;
        // let d_term = self.kd * (current_err - 2 * self.last_error + self.previous_error);

        let p_term = self.kp * current_err;
        let d_term = self.kd * ((current_err - self.last_errors[0]) / I64F34::from_num(dt));
        let i_term = self.ki
            * self.last_errors.iter().fold(I64F34::ZERO, |acc, &err| acc + err)
            * I64F34::from_num(dt)
            / I64F34::from_num(20);
        // let i_term = self.ki
        //     * ((current_err
        //         + self.last_error
        //         + self.last2
        //         + self.last3
        //         + self.last4
        //         + self.last5
        //         + self.last6)
        //         / 7)
        //     * I64F34::from_num(dt);

        // Compute final output
        let output = p_term + i_term + d_term;

        //send_bytes(format!("Current error: {}\t Output: {}\n", current_err_f32, output).as_bytes());

        // Update error history
        // self.last6 = self.last5;
        // self.last5 = self.last4;
        // self.last4 = self.last3;
        // self.last3 = self.last2;
        // self.last2 = self.last_error;
        // self.last_error = current_err;
        for i in (1..20).rev() {
            self.last_errors[i] = self.last_errors[i - 1];
        }
        self.last_errors[0] = current_err;

        output.to_num()
    }
}
