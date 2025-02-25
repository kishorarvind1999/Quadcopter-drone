#![no_std]
extern crate alloc;

use alloc::format;
use alloc::string::ToString;
use crate::comms::Message;
use core::fmt::Write;
use core::result::Result;
use micromath::F32Ext;
use tudelft_quadrupel::led::Led::{Green, Red, Yellow};
use tudelft_quadrupel::motor::{get_motors, set_motors};
use tudelft_quadrupel::time::assembly_delay;
use tudelft_quadrupel::uart::send_bytes;

//Command mappings for joystick and keyboard input
pub const LIFT_UP: i16 = 0;
pub const LIFT_DOWN: i16 = 1;
pub const ROLL_RIGHT: i16 = 2;
pub const ROLL_LEFT: i16 = 3;
pub const PITCH_DOWN: i16 = 4;
pub const PITCH_UP: i16 = 5;
pub const YAW_RIGHT: i16 = 6;
pub const YAW_LEFT: i16 = 7;
pub const EXIT: i16 = 8;
pub const NEUTRAL: i16 = 9; // Neutral state when no command is active
pub const KB_SAFE_MODE: i16 = 10;
pub const KB_PANIC_MODE: i16 = 11;
pub const KB_TRIM_THROTTLE_UP: i16 = 12;
pub const KB_TRIM_THROTTLE_DOWN: i16 = 13;
pub const KB_TRIM_ROLL_LEFT: i16 = 14;
pub const KB_TRIM_ROLL_RIGHT: i16 = 15;
pub const KB_TRIM_PITCH_UP: i16 = 16;
pub const KB_TRIM_PITCH_DOWN: i16 = 17;
pub const KB_TRIM_YAW_LEFT: i16 = 18;
pub const KB_TRIM_YAW_RIGHT: i16 = 19;
pub const KB_TRIM_YAW_CONTROL_P_UP: i16 = 20;
pub const KB_TRIM_YAW_CONTROL_P_DOWN: i16 = 21;
pub const KB_TRIM_ROLL_PITCH_CONTROL_P_UP: i16 = 22;
pub const KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN: i16 = 23;
pub const KB_TRIM_ROLL_PITCH_CONTROL_D_UP: i16 = 24;
pub const KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN: i16 = 25;
pub const MANUAL_MODE: i16 = 26;
pub const CALIBRATION_MODE: i16 = 27;
pub const YAW_CONTROLLED_MODE: i16 = 28;
pub const FULL_CONTROL_MODE: i16 = 29;
pub const NO_JOYSTICK_CONNECTED: i16 = 30;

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

pub struct YawPitchRollLift {
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    pub lift: f32,
}

impl YawPitchRollLift {
    pub fn new() -> YawPitchRollLift {
        YawPitchRollLift {
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
            lift: 0.0,
        }
    }
}

pub struct Joystick {
    command: i16,
}

impl Joystick {
    pub fn new() -> Joystick {
        Joystick { command: 9 }
    }

    pub fn set_joystick_value(&mut self, message: &Message) {
        if message.command < 10 && message.command != 8 {
            self.command = message.command
        }
    }

    pub fn check_joystick(&self) -> bool {
        if self.command == NEUTRAL { false }
        else { true }
    }
}

impl DroneMode {
    pub fn process_input(&mut self, message: &Message, joystick: &Joystick) {
        //change current state based on input
        if self.current_mode == States::Manual {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                _ => States::Manual,
            }
        } else if self.current_mode == States::Safe {
            self.current_mode = match message.command {
                MANUAL_MODE => {
                    let flag = joystick.check_joystick();
                    if flag {
                        send_bytes("Cannot switch to manual mode\n".to_string().as_bytes());
                        States::Safe
                    }
                    else {
                        send_bytes(format!("Switching to manual mode: {}\n", joystick.command).as_bytes());
                        States::Manual
                    }
                },
                KB_PANIC_MODE => States::Panic,
                _ => States::Safe,
            }
        }

        if message.command == NO_JOYSTICK_CONNECTED {
            self.current_mode = States::Panic;
        }

        //call the corresponding fn based on current state
        match self.current_mode {
            States::Safe => self.handle_safe_mode(),
            States::Panic => self.handle_panic_mode(),
            States::Manual => {
                let yprl = compute_yprl_values(message);
                self.handle_manual_mode(yprl.yaw, yprl.pitch, yprl.roll, yprl.lift);
            },
            _ => {}
        }
    }

    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
        }
    }

    pub fn handle_manual_mode(&self, yaw: f32, pitch: f32, roll: f32, lift: f32) -> [u16; 4] {
        let motors = compute_motor_values(yaw, pitch, roll, lift);
        set_motors(motors);
        send_bytes(format!("Setting motor values: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
        motors
    }

    pub fn handle_safe_mode(&self) {
        if self.current_mode == States::Safe {
            Green.toggle();
            set_motors([0, 0, 0, 0]);
            //send_bytes(b"In safe mode\n");
        }
    }

    pub fn handle_panic_mode(&mut self) {
        if self.current_mode == States::Panic {
            send_bytes(b"Entering Panic Mode\n");

            //equalize and ramp down motors in ~1sec
            let motors = get_motors();
            let mut min = motors[0]; //find the motor with the least rpm
            for i in 1..4 {
                if motors[i] < min {
                    min = motors[i];
                }
            }
            set_motors([min, min, min, min]); //equalize motors
            for i in (0..min).rev() {
                Red.toggle();
                set_motors([i, i, i, i]);
                assembly_delay(10_000); //~10ms delay
                let motors = get_motors();
                send_bytes(format!("MTR: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
            }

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
                // self.handle_manual_mode(10.0, 10.0, 10.0, 10.0);
            }
            // Todo: update this as we add all other modes
            _ => {
                if self.current_mode == States::Safe || self.current_mode == States::Manual {
                    send_bytes(b"Switching to x mode...\n");
                    self.current_mode = new_mode;
                } else if self.current_mode == States::Panic {
                    send_bytes(b"Cannot change mode from Panic Mode\n");
                } else {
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

    motors[0] = (MOTOR_MIN as f32
        + (lift_adj + pitch_adj - yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE)
        as u16;
    motors[1] = (MOTOR_MIN as f32
        + (lift_adj - roll_adj + yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE)
        as u16;
    motors[2] = (MOTOR_MIN as f32
        + (lift_adj - pitch_adj - yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE)
        as u16;
    motors[3] = (MOTOR_MIN as f32
        + (lift_adj + roll_adj + yaw_adj) * (MOTOR_MAX - MOTOR_MIN) as f32 * SCALE)
        as u16;

    motors
}

fn compute_yprl_values(message: &Message) -> YawPitchRollLift {
    let mut yprl = YawPitchRollLift::new(); //all 0
    match message.command {
        LIFT_UP => yprl.lift = message.value as f32,
        LIFT_DOWN => yprl.lift = -message.value as f32,
        ROLL_LEFT => yprl.roll = message.value as f32,
        ROLL_RIGHT => yprl.roll = -message.value as f32,
        PITCH_UP => yprl.pitch = message.value as f32,
        PITCH_DOWN => yprl.pitch = -message.value as f32,
        YAW_LEFT => yprl.yaw = message.value as f32,
        YAW_RIGHT => yprl.yaw = -message.value as f32,
        _ => {}
    }
    yprl
}

fn format_uart_status(yaw: f32, pitch: f32, roll: f32, lift: f32, motors: [u16; 4]) -> [u8; 64] {
    let mut buffer = [0u8; 64];
    let mut writer = FmtBuffer::new(&mut buffer);
    let _ = write!(
        writer,
        "MANUAL MODE: Y:{} P:{} R:{} L:{} MTR: {} {} {} {}\n",
        yaw as i32,
        pitch as i32,
        roll as i32,
        lift as i32,
        motors[0],
        motors[1],
        motors[2],
        motors[3],
    );
    buffer
}

struct FmtBuffer<'a> {
    buffer: &'a mut [u8],
    position: usize,
}

impl<'a> FmtBuffer<'a> {
    fn new(buffer: &'a mut [u8]) -> Self {
        Self {
            buffer,
            position: 0,
        }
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

pub fn check(input: u8) -> Result<DroneMode, StateError> {
    match input {
        0 => Ok(DroneMode {
            current_mode: States::Safe,
        }),
        1 => Ok(DroneMode {
            current_mode: States::Panic,
        }),
        2 => Ok(DroneMode {
            current_mode: States::Manual,
        }),
        3 => Ok(DroneMode {
            current_mode: States::Calibration,
        }),
        4 => Ok(DroneMode {
            current_mode: States::YawControl,
        }),
        5 => Ok(DroneMode {
            current_mode: States::FullControl,
        }),
        6 => Ok(DroneMode {
            current_mode: States::HeightControl,
        }),
        _ => Err(StateError::ModeError),
    }
}
