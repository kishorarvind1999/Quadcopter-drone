#![no_std]
extern crate alloc;

use crate::comms::Message;
use crate::kalman_filter::KalmanFilter;
use crate::pid::PID;
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::format;
use alloc::string::ToString;
use core::fmt::Write;
use core::result::Result;
use micromath::F32Ext;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::led::Led::{Green, Red, Yellow};
use tudelft_quadrupel::motor::{get_motors, set_motors};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::assembly_delay;
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use tudelft_quadrupel::uart::send_bytes;

//Command mappings for joystick and keyboard input
pub const LIFT_UP: i16 = 0;
pub const LIFT_NEUTRAL: i16 = 1;
pub const ROLL_RIGHT: i16 = 2;
pub const ROLL_LEFT: i16 = 3;
pub const PITCH_DOWN: i16 = 4;
pub const PITCH_UP: i16 = 5;
pub const YAW_RIGHT: i16 = 6;
pub const YAW_LEFT: i16 = 7;
pub const EXIT: i16 = 8;
pub const NEUTRAL: i16 = 9;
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
pub const RAW_SENSING_MODE: i16 = 32;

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
    RawSensing,
    HeightControl,
}

pub struct DroneMode {
    pub current_mode: States,
    pub last_message: Message,
    pub ypr_setpoint: YawPitchRoll,
    pub pressure_setpoint: u32,
    pub joystick_yprl: YawPitchRollLift,
    pub keyboard_trim_yprl: YawPitchRollLift,
    pub ack: i16,

    // raw more stuff
    pub yaw_kf: KalmanFilter,
    pub pitch_kf: KalmanFilter,
    pub roll_kf: KalmanFilter,
    pub last_update: Instant, //for dt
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

pub struct Kalman {
    yaw_kf: KalmanFilter,
    pitch_kf: KalmanFilter,
    roll_kf: KalmanFilter,
    last_update: Instant,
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
        if self.command == NEUTRAL || self.command == LIFT_NEUTRAL {
            send_bytes(format!("the command in check_joystick {}", self.command).as_bytes());
            false
        } else {
            true
        }
    }
}

impl DroneMode {
    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
            last_message: Message::new(),
            ypr_setpoint: YawPitchRoll {
                yaw: 0.0,
                pitch: 0.0,
                roll: 0.0,
            },
            pressure_setpoint: 0,
            joystick_yprl: YawPitchRollLift {
                yaw: 0,
                pitch: 0,
                roll: 0,
                lift: 0,
            },
            keyboard_trim_yprl: YawPitchRollLift {
                yaw: 0,
                pitch: 0,
                roll: 0,
                lift: 0,
            },
            ack: 0,


            // raw modre values
            yaw_kf: KalmanFilter::new(),
            pitch_kf: KalmanFilter::new(),
            roll_kf: KalmanFilter::new(),
            last_update: Instant::now(),
        }
    }

    ///change state based on input
    pub fn process_input(
        &mut self,
        message: &Message,
        joystick: &Joystick,
        ypr: &YawPitchRoll,
        pid: &mut PID,
    ) {
        if self.current_mode == States::Manual {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                CALIBRATION_MODE => States::Calibration,
                YAW_CONTROLLED_MODE => States::YawControl,
                FULL_CONTROL_MODE => States::FullControl,

                _ => States::Manual,
            }
        } else if self.current_mode == States::Safe {
            self.current_mode = match message.command {
                MANUAL_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes(
                            "Cannot switch to manual mode as joystick is not in neutral\n"
                                .to_string()
                                .as_bytes(),
                        );
                        States::Safe
                    } else {
                        send_bytes(
                            format!("Switching to manual mode: {}\n", joystick.command).as_bytes(),
                        );
                        States::Manual
                    }
                }
                KB_PANIC_MODE => States::Panic,
                CALIBRATION_MODE => States::Calibration,
                YAW_CONTROLLED_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes(
                            "Cannot switch to yaw control mode as joystick is not in neutral\n"
                                .to_string()
                                .as_bytes(),
                        );
                        States::Safe
                    } else {
                        send_bytes(
                            format!("Switching to yaw control mode: {}\n", joystick.command)
                                .as_bytes(),
                        );
                        States::YawControl
                    }
                }
                FULL_CONTROL_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes(
                            "Cannot switch to full control mode as joystick is not in neutral\n"
                                .to_string()
                                .as_bytes(),
                        );
                        States::Safe
                    } else {
                        send_bytes(
                            format!("Switching to full control mode: {}\n", joystick.command)
                                .as_bytes(),
                        );
                        States::FullControl
                    }
                }
                RAW_SENSING_MODE => {
                    let flag = joystick.check_joystick(); //checks if joystick is in neutral
                    if flag {
                        send_bytes(
                            "Cannot switch to raw mode as joystick is not in neutral\n"
                                .to_string()
                                .as_bytes(),
                        );
                        States::Safe
                    } else {
                        send_bytes(
                            format!("Switching to raw mode: {}\n", joystick.command).as_bytes(),
                        );
                        States::RawSensing
                    }
                }
                _ => States::Safe,
            }
        } else if self.current_mode == States::Calibration {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                NEUTRAL => States::Calibration,
                _ => States::Calibration,
            }
        } else if self.current_mode == States::YawControl {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                MANUAL_MODE => States::Manual,
                _ => States::YawControl,
            }
        } else if self.current_mode == States::FullControl {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                MANUAL_MODE => States::Manual,
                _ => States::FullControl,
            }
        }

        if message.command == NO_JOYSTICK_CONNECTED {
            self.current_mode = States::Panic;
        }

        self.process_state(message, ypr, pid);
    }

    ///call the corresponding fn based on current state
    pub fn process_state(&mut self, message: &Message, ypr: &YawPitchRoll, pid: &mut PID) {
        match self.current_mode {
            States::Safe => self.handle_safe_mode(),
            States::Panic => self.handle_panic_mode(message),
            States::Manual => {
                if self.last_message != *message {
                    let motors = self.handle_manual_mode(message);
                    set_motors(motors);
                    self.last_message = message.clone();
                }
            }
            States::Calibration => self.handle_calibration_mode(message, ypr),
            States::YawControl => self.handle_yaw_control_mode(&message, &ypr, pid),

            // todo: fix switch
            // States::FullControl => self.handle_full_control_mode(&message, &ypr, pid),
            // States::RawSensing => self.handle_raw_sensing_mode(&message, &ypr, pid),

            States::FullControl => self.handle_raw_sensing_mode(&message, &ypr, pid),
            States::RawSensing => self.handle_full_control_mode(&message, &ypr, pid),

            _ => {}
        }
    }

    pub fn handle_manual_mode(&mut self, message: &Message) -> [u16; 4] {
        // Problem with this technique is when we drop the joystick fast to the neutral possition this will not work and probeblmy create many problems
        match message.command {
            // Joystick commands
            LIFT_UP | LIFT_NEUTRAL => {
                let lift = message.value as i16;
                self.joystick_yprl.lift = if lift.abs() < 200 { 0 } else { lift };
            }
            NEUTRAL => {
                self.joystick_yprl.yaw = 0;
                self.joystick_yprl.pitch = 0;
                self.joystick_yprl.roll = 0;
            }
            PITCH_UP | PITCH_DOWN => {
                let pitch = message.value as i16;
                self.joystick_yprl.pitch = if pitch.abs() < 200 {
                    0
                } else if pitch > 0 {
                    pitch - 200
                } else {
                    pitch + 200
                };
            }
            ROLL_LEFT | ROLL_RIGHT => {
                let roll = message.value as i16;
                self.joystick_yprl.roll = if roll.abs() < 200 {
                    0
                } else if roll > 0 {
                    roll - 200
                } else {
                    roll + 200
                };
            }
            YAW_LEFT | YAW_RIGHT => {
                let yaw = message.value as i16;
                self.joystick_yprl.yaw = if yaw.abs() < 200 {
                    0
                } else if yaw > 0 {
                    yaw - 200
                } else {
                    yaw + 200
                };
            }

            // Keyboard commands: add the value to the existing stored value.
            KB_TRIM_THROTTLE_UP | KB_TRIM_THROTTLE_DOWN => {
                let delta = message.value as i16;
                if delta.abs() >= 50 {
                    self.keyboard_trim_yprl.lift += delta;
                }
            }
            KB_TRIM_PITCH_UP | KB_TRIM_PITCH_DOWN => {
                let delta = message.value as i16;
                if delta.abs() >= 50 {
                    self.keyboard_trim_yprl.pitch += delta;
                }
            }
            KB_TRIM_ROLL_LEFT | KB_TRIM_ROLL_RIGHT => {
                let delta = message.value as i16;
                if delta.abs() >= 50 {
                    self.keyboard_trim_yprl.roll += delta;
                }
            }
            KB_TRIM_YAW_LEFT | KB_TRIM_YAW_RIGHT => {
                let delta = message.value as i16;
                if delta.abs() >= 50 {
                    self.keyboard_trim_yprl.yaw += delta;
                }
            }
            _ => {}
        }

        let combined_yprl = YawPitchRollLift {
            yaw: self.joystick_yprl.yaw + self.keyboard_trim_yprl.yaw,
            pitch: self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
            roll: self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
            lift: self.joystick_yprl.lift + self.keyboard_trim_yprl.lift,
        };

        //send_bytes(format!("YPRL values: {} {} {} {}\n\n", combined_yprl.yaw, combined_yprl.pitch, combined_yprl.roll, combined_yprl.lift).as_bytes());

        let motors = compute_motor_values(
            combined_yprl.yaw,
            combined_yprl.pitch,
            combined_yprl.roll,
            combined_yprl.lift,
        );

        motors
    }

    pub fn handle_safe_mode(&mut self) {
        if self.current_mode == States::Safe {
            // send_bytes(b"Entering Safe Mode\n");

            Green.toggle();
            set_motors([0, 0, 0, 0]);
            self.joystick_yprl = YawPitchRollLift {
                yaw: 0,
                pitch: 0,
                roll: 0,
                lift: 0,
            };
            self.keyboard_trim_yprl = YawPitchRollLift {
                yaw: 0,
                pitch: 0,
                roll: 0,
                lift: 0,
            };
            //send_bytes(b"In safe mode\n");
        }
    }

    pub fn handle_panic_mode(&mut self, message: &Message) {
        if self.last_message != *message || self.ack > 60 {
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
                send_bytes(
                    format!(
                        "MTR: {} {} {} {}\n",
                        motors[0], motors[1], motors[2], motors[3]
                    )
                    .as_bytes(),
                );
            }

            self.current_mode = States::Safe;
            self.handle_safe_mode();
        }
    }

    pub fn handle_calibration_mode(&mut self, message: &Message, ypr: &YawPitchRoll) {
        if message.command == CALIBRATION_MODE {
            send_bytes(b"Entering Calibration Mode\n");
            let pressure = read_pressure();
            self.ypr_setpoint = *ypr;
            self.pressure_setpoint = pressure;

            send_bytes(
                format!(
                    "Setpoints saved - Pressure, YPRL: {} {} {} {} {}\n",
                    self.pressure_setpoint,
                    self.ypr_setpoint.yaw,
                    self.ypr_setpoint.pitch,
                    self.ypr_setpoint.roll,
                    self.pressure_setpoint
                )
                .as_bytes(),
            );

            // Todo: Check if we need to switch to safe mode after calibration
            send_bytes(b"Calibration done!\n");
            self.last_message = message.clone();
        }
    }

    pub fn handle_yaw_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid: &mut PID,
    ) {
        //calculate motor values from joystick input - same as manual mode
        let mut motors = self.handle_manual_mode(message);

        let mut ypr_max = 0;
        if self.joystick_yprl.lift > 300 {
            ypr_max = 400 - self.joystick_yprl.lift;
        } else {
            ypr_max = self.joystick_yprl.lift - 200;
        }

        //get the correction value from PID controller and add that to the motor values
        let yaw_correction = pid.pid_correction(self.ypr_setpoint.yaw, ypr.yaw);
        let yaw_correction = adjust_input(yaw_correction as i16, ypr_max);

        if self.joystick_yprl.lift >= 200 {
            motors[0] = (motors[0] as i16 - yaw_correction).max(0) as u16;
            motors[1] = (motors[1] as i16 + yaw_correction).max(0) as u16;
            motors[2] = (motors[2] as i16 - yaw_correction).max(0) as u16;
            motors[3] = (motors[3] as i16 + yaw_correction).max(0) as u16;
        }

        //let error = self.ypr_setpoint.yaw - ypr.yaw;
        // send_bytes(format!("Error: {}\tYaw correction: {}\n", error, yaw_correction).as_bytes());

        set_motors(motors)
    }

    pub fn handle_full_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid: &mut PID,
    ) {
        //calculate motor values from joystick input - same as manual mode
        let mut motors = self.handle_manual_mode(message);

        //get the correction value from PID controller and add that to the motor values
        let yaw_correction = pid
            .pid_correction(self.ypr_setpoint.yaw, ypr.yaw)
            .clamp(-100, 100);
        let pitch_correction = pid
            .pid_correction(self.ypr_setpoint.pitch, ypr.pitch)
            .clamp(-100, 100);
        let roll_correction = pid
            .pid_correction(self.ypr_setpoint.roll, ypr.roll)
            .clamp(-100, 100);

        motors[0] = (motors[0] as i32 - yaw_correction + pitch_correction).max(0) as u16;
        motors[1] = (motors[1] as i32 + yaw_correction - roll_correction).max(0) as u16;
        motors[2] = (motors[2] as i32 - yaw_correction - pitch_correction).max(0) as u16;
        motors[3] = (motors[3] as i32 + yaw_correction + roll_correction).max(0) as u16;
        send_bytes(
            format!(
                "Yaw correction, Pitch correction, Roll correction: {} {} {}\n",
                yaw_correction, pitch_correction, roll_correction
            )
            .as_bytes(),
        );

        set_motors(motors)
    }

    pub fn handle_raw_sensing_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid: &mut PID,
    ) {
        send_bytes(b"Raw Mode\n");

        let mut motors = self.handle_manual_mode(message);

        let now_val = Instant::now();
        let dt = now_val.duration_since(self.last_update).as_secs_f32();
        self.last_update = now_val; // Update timestamp
    
        // Read raw accelerometer and gyroscope data
        let (accel, gyro) = read_raw().unwrap();
    
        let yaw_acc = accel.z as f32;
        let pitch_acc = accel.x as f32;
        let roll_acc = accel.y as f32;
        
        let yaw_g = gyro.z as f32;
        let pitch_g = gyro.x as f32;
        let roll_g = gyro.y as f32;
        
        // Sensor Fusion: Combine gyro integration + accelerometer correction
        let yaw_angle = self.yaw_kf.update(ypr.yaw + yaw_g * dt, yaw_acc, dt);
        let pitch_angle = self.pitch_kf.update(ypr.pitch + pitch_g * dt, pitch_acc, dt);
        let roll_angle = self.roll_kf.update(ypr.roll + roll_g * dt, roll_acc, dt);
        
        let yaw_correction = pid.pid_correction(self.ypr_setpoint.yaw, yaw_angle).clamp(-100, 100);
        let pitch_correction = pid.pid_correction(self.ypr_setpoint.pitch, pitch_angle).clamp(-100, 100);
        let roll_correction = pid.pid_correction(self.ypr_setpoint.roll, roll_angle).clamp(-100, 100);
    

        // send_bytes(
        //     format!(
        //         "pitch kf, dt  {:?}\n",
        //         pitch_correction, 
        //     )
        //     .as_bytes());


        // send_bytes(
        //     format!(
        //         "roll kf, dt  {:?}\n",
        //         roll_correction, 
        //     )
        //     .as_bytes());


        //     send_bytes(
        //     format!(
        //         "yaw kf, dt  {:?}\n",
        //         yaw_correction, 
        //     )
        //     .as_bytes());


        // send_bytes(
        //     format!(
        //         "pitch kf, dt  {:?}}\n",
        //         yaw_correction, pitch_correction, roll_correction
        //     )
        //     .as_bytes(),
        // );


        motors[0] = (motors[0] as i32 - yaw_correction + pitch_correction).max(0) as u16;
        motors[1] = (motors[1] as i32 + yaw_correction - roll_correction).max(0) as u16;
        motors[2] = (motors[2] as i32 - yaw_correction - pitch_correction).max(0) as u16;
        motors[3] = (motors[3] as i32 + yaw_correction + roll_correction).max(0) as u16;

        set_motors(motors)

    }
    
}

fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    const OFFSET: u16 = 0;
    let mut motors = [0; 4];

    let lift = adjust_throttle(lift);
    let mut ypr_max = 0;
    if lift > 300 {
        ypr_max = 400 - lift;
    } else {
        ypr_max = lift - 200;
    }

    let pitch = adjust_input(pitch, ypr_max);
    let yaw = adjust_input(yaw, ypr_max);
    let roll = adjust_input(roll, ypr_max);

    if lift >= 200 {
        motors[0] = (lift + pitch - yaw + OFFSET as i16).max(0) as u16;
        motors[1] = (lift - roll + yaw + OFFSET as i16).max(0) as u16;
        motors[2] = (lift - pitch - yaw + OFFSET as i16).max(0) as u16;
        motors[3] = (lift + roll + yaw + OFFSET as i16).max(0) as u16;
    }

    motors
}

fn adjust_input(value: i16, max: i16) -> i16 {
    let max = max.abs();
    value.clamp(-max, max)
}

fn adjust_throttle(value: i16) -> i16 {
    value.clamp(0, 400)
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

/*
// fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
//     const OFFSET: u16 = 0;
//     let mut motors = [0; 4];

//     let lift =adjust_throttle(lift);
//     let ypr_max = lift - 200;

//     let pitch =adjust_input(pitch, ypr_max);
//     let yaw =adjust_input(yaw, ypr_max);
//     let roll =adjust_input(roll, ypr_max);

//     if lift >= 200 {
//         motors[0] = (lift + pitch - yaw + OFFSET as i16).max(200) as u16;
//         motors[1] = (lift - roll + yaw + OFFSET as i16).max(200) as u16;
//         motors[2] = (lift - pitch - yaw + OFFSET as i16).max(200) as u16;
//         motors[3] = (lift + roll + yaw + OFFSET as i16).max(200) as u16;
//     }

//     motors
// }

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
        //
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

fn compute_yprl_values(message: &Message) -> YawPitchRollLift {
    let mut yprl = YawPitchRollLift::new();
    match message.command {
        LIFT_UP | KB_TRIM_THROTTLE_UP => yprl.lift = message.value as i16,
        KB_TRIM_THROTTLE_DOWN => yprl.lift = message.value as i16,
        ROLL_LEFT | KB_TRIM_ROLL_LEFT => yprl.roll = message.value as i16,
        ROLL_RIGHT | KB_TRIM_ROLL_RIGHT => yprl.roll = message.value as i16,
        PITCH_UP | KB_TRIM_PITCH_UP => yprl.pitch = message.value as i16,
        PITCH_DOWN | KB_TRIM_PITCH_DOWN => yprl.pitch = message.value as i16,
        YAW_LEFT | KB_TRIM_YAW_LEFT => yprl.yaw = message.value as i16,
        YAW_RIGHT | KB_TRIM_YAW_RIGHT => yprl.yaw = message.value as i16,
        _ => {}
    }

    // send_bytes(format!(
    //     "Y{:?} P{:?} R{:?} L{:?}\n",
    //     yprl.roll, yprl.pitch, yprl.roll, yprl.lift
    // ).as_bytes());


    yprl
}

 */
