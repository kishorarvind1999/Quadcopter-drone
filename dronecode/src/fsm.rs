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
use tudelft_quadrupel::barometer::read_pressure;
use crate::pid::PID;
use crate::yaw_pitch_roll::YawPitchRoll;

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
pub const ACKNOWLEDGE_MESSAGE: i16 = 31;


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
    pub current_mode: States,
    pub last_message: Message,
    pub ypr_offset: YawPitchRoll,
    pub pressure_offset: u32,
}

#[derive(Debug)]
pub struct YawPitchRollLift {
    pub yaw: i16,
    pub pitch: i16,
    pub roll: i16,
    pub lift: i16,
}

impl YawPitchRollLift {
    pub fn new() -> YawPitchRollLift {
        YawPitchRollLift {
            yaw: 0,
            pitch: 0,
            roll: 0,
            lift: 0,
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
    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
            last_message: Message::new(),
            ypr_offset: YawPitchRoll {yaw: 0.0, pitch: 0.0, roll: 0.0},
            pressure_offset: 0,
        }
    }

    ///change current state based on input
    pub fn process_input(&mut self, message: &Message, joystick: &Joystick, ypr: &YawPitchRoll, pid: &mut PID) {
        if self.current_mode == States::Manual {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                CALIBRATION_MODE => States::Calibration,
                YAW_CONTROLLED_MODE => States::YawControl,
                _ => States::Manual,
            }
        } else if self.current_mode == States::Safe {
            self.current_mode = match message.command {
                MANUAL_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes("Cannot switch to manual mode as joystick is not in neutral\n".to_string().as_bytes());
                        States::Safe
                    }
                    else {
                        send_bytes(format!("Switching to manual mode: {}\n", joystick.command).as_bytes());
                        States::Manual
                    }
                },
                KB_PANIC_MODE => States::Panic,
                CALIBRATION_MODE => States::Calibration,
                YAW_CONTROLLED_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes("Cannot switch to yaw control mode as joystick is not in neutral\n".to_string().as_bytes());
                        States::Safe
                    }
                    else {
                        send_bytes(format!("Switching to yaw control mode: {}\n", joystick.command).as_bytes());
                        States::YawControl
                    }
                }
                _ => States::Safe,
            }
        } else if self.current_mode == States::YawControl {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                MANUAL_MODE => States::Manual,
                _ => States::YawControl,
            }
        }

        if message.command == NO_JOYSTICK_CONNECTED {
            self.current_mode = States::Panic;
        }

        self.process_state(message, ypr, pid);

    }

    ///call the corresponding fn based on current state
    pub fn process_state(&mut self, message: &Message, ypr: &YawPitchRoll, pid: &mut PID){
        match self.current_mode {
            States::Safe => self.handle_safe_mode(),
            States::Panic => self.handle_panic_mode(),
            States::Manual => {
                if self.last_message != *message {
                    let mut yprl = compute_yprl_values(message);

                    // Todo: check if this is needed here
                    // yprl.yaw -= self.yprl_offset.yaw;
                    // yprl.pitch -= self.yprl_offset.pitch;
                    // yprl.roll -= self.yprl_offset.roll;
                    // yprl.lift -= self.yprl_offset.lift;

                    let motors = self.handle_manual_mode(yprl.yaw, yprl.pitch, yprl.roll, yprl.lift);
                    send_bytes(format!("YPRL values: {} {} {} {}\n\n", yprl.yaw, yprl.pitch, yprl.roll, yprl.lift).as_bytes());
                    send_bytes(format!("Setting motor values: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
                    self.last_message = message.clone();
                }
            },
            States::Calibration => self.handle_calibration_mode(ypr),
            States::YawControl => self.handle_yaw_control_mode(&message, &ypr, pid),
            _ => {}
        }
    }

    pub fn handle_manual_mode(&self, yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
        // send_bytes(b"Entering Manual Mode\n");
        // set_motors([0,0,0,0]);
        let (yaw_trim, pitch_trim, roll_trim, lift_trim) = keyboard_trim_input();

        let motors = compute_motor_values_2(
            yaw + yaw_trim,
            pitch + pitch_trim,
            roll + roll_trim,
            lift + lift_trim,
        );

        set_motors(motors);

        let msg = format_uart_status(yaw, pitch, roll, lift, motors);
        send_bytes(&msg[..]);
        // send_bytes(b"Entering Manual Mode");
        // todo: leds just to test. Remove after testing with drone
        // for _ in 0..5 {
        //     // Red.toggle();
        //     Yellow.toggle();

        //     assembly_delay(1_000_000);
        // }
        //send_bytes(format!("Setting motor values: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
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

    pub fn handle_calibration_mode(&mut self, ypr: &YawPitchRoll) {
        send_bytes(b"Entering Calibration Mode\n");
        let pressure = read_pressure();
        self.ypr_offset = *ypr;
        self.pressure_offset = pressure;

        send_bytes(format!("Setpoints saved - YPRL: {} {} {} {}\n", self.ypr_offset.yaw, self.ypr_offset.pitch, self.ypr_offset.roll, self.pressure_offset).as_bytes());

        // Todo: Check if we need to switch to safe mode after calibration
        send_bytes(b"Calibration done! Switching to Safe Mode.\n");
        self.current_mode = States::Safe;
        self.handle_safe_mode();
    }


    pub fn handle_yaw_control_mode(&mut self, message: &Message, ypr: &YawPitchRoll, pid: &mut PID){
        //calculate motor values from joystick input - same as manual mode
        let yprl = compute_yprl_values(message);
        let mut motors = compute_motor_values(yprl.yaw, yprl.pitch, yprl.roll, yprl.lift);

        //get the correction value from PID controller and add that to the motor values
        let yaw_correction = pid.pid_correction(self.ypr_offset.yaw as i16, ypr.yaw as i16);
        motors[0] += yaw_correction;
        motors[1] -= yaw_correction;
        motors[2] += yaw_correction;
        motors[3] -= yaw_correction;
        send_bytes(format!("Yaw correction: {}\n", yaw_correction).as_bytes());

        set_motors(motors)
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

fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    const MOTOR_MAX: u16 = 600;
    const MOTOR_MIN: u16 = 200;
    const SCALE: i16 = 100;

    // if lift == 0.0 {
    //     return [0, 0, 0, 0];
    // }

    let mut motors = [MOTOR_MIN; 4];

    let yaw_adj = adjust_input(yaw);
    let pitch_adj =adjust_input(pitch);
    let roll_adj = adjust_input(roll);
    let lift_adj = adjust_input(lift);


    // let yaw_adj = (yaw);
    // let pitch_adj =(pitch);
    // let roll_adj = (roll);
    // let lift_adj = (lift);

    // send_bytes(format!("Y{}P{}R{}L{}",yaw_adj, pitch_adj, roll_adj, lift_adj).as_bytes());
// (905*(400)

    motors[0] = ((lift_adj + pitch_adj) * 2/5 - yaw_adj * 1/10000)
        as u16;
    motors[1] = ((lift_adj - roll_adj) * 2/5  + yaw_adj * 1/10000)
        as u16;
    motors[2] = ((lift_adj - pitch_adj) * 2/5 - yaw_adj * 1/10000)
        as u16;
    motors[3] = ((lift_adj + roll_adj) * 2/5 + yaw_adj * 1/10000)
        as u16;

    motors
}



fn compute_yprl_values(message: &Message) -> YawPitchRollLift {
    let mut yprl = YawPitchRollLift::new(); //all 0
    match message.command {
        LIFT_UP | KB_TRIM_THROTTLE_UP => yprl.lift = -message.value as i16,
        LIFT_DOWN | KB_TRIM_THROTTLE_DOWN => yprl.lift = message.value as i16,
        ROLL_LEFT | KB_TRIM_ROLL_LEFT => yprl.roll = -message.value as i16,
        ROLL_RIGHT | KB_TRIM_ROLL_RIGHT => yprl.roll = message.value as i16,
        PITCH_UP | KB_TRIM_PITCH_UP => yprl.pitch = message.value as i16,
        PITCH_DOWN | KB_TRIM_PITCH_DOWN => yprl.pitch = -message.value as i16,
        YAW_LEFT | KB_TRIM_YAW_LEFT => yprl.yaw = message.value as i16,
        YAW_RIGHT | KB_TRIM_YAW_RIGHT => yprl.yaw = -message.value as i16,
        _ => {}
    }

    // send_bytes(format!(
    //     "Y{:?} P{:?} R{:?} L{:?}\n",
    //     yprl.roll, yprl.pitch, yprl.roll, yprl.lift
    // ).as_bytes());


    yprl
}

fn compute_motor_values_2(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    const OFFSET: u16 = 200;
    let mut motors = [0; 4];

    motors[0] = (lift + pitch - yaw + OFFSET as i16) as u16;
    motors[1] = (lift - roll + yaw + OFFSET as i16) as u16;
    motors[2] = (lift - pitch - yaw + OFFSET as i16) as u16;
    motors[3] = (lift + roll + yaw + OFFSET as i16) as u16;

    motors
}



fn format_uart_status(yaw: i16, pitch: i16, roll: i16, lift: i16, motors: [u16; 4]) -> [u8; 64] {
    let mut buffer = [0u8; 64];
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

fn adjust_input(value: i16) -> i16 {
    value.clamp(-1000, 1000)
}

fn adjust_throttle(value: i16) -> i16 {
    value.clamp(0, 2000)
}

fn keyboard_trim_input() -> (i16, i16, i16, i16) {
    (0, 0, 0, 0) // todo: need to be tested
}
