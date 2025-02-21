#![no_std]
extern crate alloc;

use core::result::Result;
use core::fmt::Write;
use micromath::F32Ext;
use tudelft_quadrupel::motor::set_motors;
use tudelft_quadrupel::uart::send_bytes;
use tudelft_quadrupel::led::Led::{Green, Red, Yellow};
use tudelft_quadrupel::time::assembly_delay;


#[derive(Debug)]
pub enum StateError {
    ModeError,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum States {
    #[default]
    Safe,
    Panic,
    Manual,
    Calibration,
    YawControl,
    FullControl,
    HeightControl,
}

pub struct DroneMode {
    pub(crate) current_mode: States,
}

impl DroneMode {
    pub fn check(input: u8) -> Result<Self, StateError> {
        match input {
            0 => Ok(DroneMode { current_mode: States::Safe }),
            1 => Ok(DroneMode { current_mode: States::Panic }),
            2 => Ok(DroneMode { current_mode: States::Manual }),
            3 => Ok(DroneMode { current_mode: States::Calibration }),
            4 => Ok(DroneMode { current_mode: States::YawControl }),
            5 => Ok(DroneMode { current_mode: States::FullControl }),
            6 => Ok(DroneMode { current_mode: States::HeightControl }),
            _ => Err(StateError::ModeError),
        }
    }
}

impl DroneMode {
    pub fn manual_mode(&self, input: &mut DroneMode, yaw: f32, pitch: f32, roll: f32, lift: f32) -> [u16; 4] {
        // if lift > 0.0 {
        //     *input = DroneMode { current_mode: States::Safe };
        //     send_bytes(b"ERROR: Lift must be 0 to enter Manual Mode\n");
        //     return [0, 0, 0, 0];
        // }

        *input = DroneMode { current_mode: States::Manual };
        send_bytes(b"Entering Manual Mode\n");

        let (yaw_trim, pitch_trim, roll_trim, lift_trim) = keyboard_trim_input();

        let motors = compute_motor_values(
            yaw + yaw_trim,
            pitch + pitch_trim,
            roll + roll_trim,
            lift + lift_trim
        );
        set_motors(motors);

        let msg = format_uart_status(yaw, pitch, roll, lift, motors);
        send_bytes(&msg[..]);
        send_bytes(b"Entering Manual Mode");
        // todo: leds just to test. Remove after testing with drone
        for _ in 0..5 {
            // Red.toggle();
            Green.toggle();

            assembly_delay(1_000_000);
        }
        motors
    }
    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
        }
    }

    pub fn handle_safe_mode(&self) {
        if self.current_mode == States::Safe {
            // Green led for safe mode. Todo: this is only for testing, remove later
            Green.toggle();
            set_motors([0, 0, 0, 0]);
            send_bytes(b"In safe mode\n");
        }
    }
        pub fn handle_panic_mode(&mut self) {
            if self.current_mode == States::Panic {
                send_bytes(b"Entering Panic Mode\n");
    
                // Todo: put in correct values
                // set_motors([100, 100, 100, 100]);
                set_motors([0, 0, 0, 0]);
                // Blink red LED during panic mode
                for _ in 0..5 {
                    Red.toggle();
                    assembly_delay(1_000_000);
                }
                // Stop motors and enter Safe Mode
                send_bytes(b"Switching to Safe Mode.\n");
    
                self.current_mode = States::Safe;
                self.handle_safe_mode();
            }
        }
    // Mode transitions 
    pub fn set_mode(&mut self, new_mode: States) {
        match new_mode {
            States::Safe => {
                self.current_mode = States::Safe;
                self.handle_safe_mode();
            }
            States::Panic => {
                self.current_mode = States::Panic;
                self.handle_panic_mode();
            }

            States::Manual => {
                self.current_mode = States::Manual;
                self.manual_mode(&mut DroneMode { current_mode: States::Manual },10.0,10.0,10.0,10.0);
            }
            // Todo: update this as we add all other modes
            _ => {
                if self.current_mode == States::Safe||self.current_mode == States::Manual {
                    send_bytes(b"Switching to x mode...\n");
                    self.current_mode = new_mode;
                } 
                else if self.current_mode==States::Panic {
                    send_bytes(b"Cannot change mode from Panic Mode\n");
                }
                else {
                    send_bytes(b"Mode change not allowed\n");
                }
            }
        }
    }
    
}

fn compute_motor_values(yaw: f32, pitch: f32, roll: f32, lift: f32) -> [u16; 4] {
    const MOTOR_MAX: u16 = 600;
    const MOTOR_MIN: u16 = 200;
    const SCALE: f32 = 0.8;

    // if lift == 0.0 {
    //     return [0, 0, 0, 0];
    // }

    let mut motors = [MOTOR_MIN; 4];

    let yaw_adj = adjust_input(yaw);
    let pitch_adj = adjust_input(pitch);
    let roll_adj = adjust_input(roll);
    let lift_adj = adjust_input(lift);

    motors[0] = (MOTOR_MIN as f32 + (lift_adj + pitch_adj - yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE) as u16;
    motors[1] = (MOTOR_MIN as f32 + (lift_adj - roll_adj + yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE) as u16;
    motors[2] = (MOTOR_MIN as f32 + (lift_adj - pitch_adj - yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE) as u16;
    motors[3] = (MOTOR_MIN as f32 + (lift_adj + roll_adj + yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE) as u16;

    motors
}

fn format_uart_status(yaw: f32, pitch: f32, roll: f32, lift: f32,motors:[u16; 4] ) -> [u8; 64] {
    let mut buffer = [0u8; 64];
    let mut writer = FmtBuffer::new(&mut buffer);
    let _ = write!(writer, "MANUAL MODE: Y:{} P:{} R:{} L:{} MTR: {} {} {} {}\n", yaw as i32, pitch as i32, roll as i32, lift as i32, motors[0],motors[1],motors[2],motors[3], );
    buffer
}

struct FmtBuffer<'a> {
    buffer: &'a mut [u8],
    position: usize,
}

impl<'a> FmtBuffer<'a> {
    fn new(buffer: &'a mut [u8]) -> Self {
        Self { buffer, position: 0 }
    }
}

impl<'a> Write for FmtBuffer<'a> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let remaining = self.buffer.len().saturating_sub(self.position);

        if bytes.len() > remaining {
            return Err(core::fmt::Error);
        }

        self.buffer[self.position..][..bytes.len()].copy_from_slice(bytes);
        self.position += bytes.len();
        Ok(())
    }
}

fn adjust_input(value: f32) -> f32 {
    value.clamp(-1.0, 1.0)
}

fn keyboard_trim_input() -> (f32, f32, f32, f32) {
    (0.0, 0.0, 0.0, 0.0) // todo: need to be tested
}
