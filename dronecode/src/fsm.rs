#![no_std]
extern crate alloc;

use crate::comms::Message;
use crate::kalman_filter::KalmanFilter;
use crate::pid::{I32F6, PID};
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::format;
use alloc::string::ToString;
use core::f32::consts::PI;
use core::fmt::Write;
use core::ptr::write_bytes;
use core::result::Result;
use micromath::F32Ext;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::fixed::traits::FixedSigned;
use tudelft_quadrupel::flash;
use tudelft_quadrupel::led::Led::{Green, Red, Yellow};
use tudelft_quadrupel::motor::{get_motors, set_motors};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::assembly_delay;
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use tudelft_quadrupel::uart::send_bytes;

// Command mappings for joystick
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

// Command mappings for keyboard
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

// Mode transition commands
pub const MANUAL_MODE: i16 = 26;
pub const CALIBRATION_MODE: i16 = 27;
pub const YAW_CONTROLLED_MODE: i16 = 28;
pub const FULL_CONTROL_MODE: i16 = 29;

// Add a new command constant for no joystick connected or connection is not working
pub const NO_JOYSTICK_CONNECTED: i16 = 30;
pub const ACKNOWLEDGE_MESSAGE: i16 = 31;

// Command mappings for yaw control tuning (for UI buttons)
pub const KP_CONST_PLUS: i16 = 32;
pub const KP_CONST_MINUS: i16 = 33;
pub const KD_CONST_PLUS: i16 = 34;
pub const KD_CONST_MINUS: i16 = 35;
pub const KI_CONST_PLUS: i16 = 36;
pub const KI_CONST_MINUS: i16 = 37;

// raw mode mapping
pub const RAW_SENSING_MODE: i16 = 38;

// todo: check flash stuff
static mut FLASH_INDEX: u32 = 0x000000; // Start address
static mut FLASH_READ_INDEX: u32 = 0x000000; // Start address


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
    ReadLogs,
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
    pub last_yaw: f32,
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
    command_1: i16,
    command_2: i16,
}

// pub struct Kalman {
//     yaw_kf: KalmanFilter,
//     pitch_kf: KalmanFilter,
//     roll_kf: KalmanFilter,
//     last_update: Instant,
// }

pub struct Kalman {
    yaw_kf: KalmanFilter,
    pitch_kf: KalmanFilter,
    roll_kf: KalmanFilter,
    last_update: Instant,
}

impl Joystick {
    pub fn new() -> Joystick {
        Joystick {
            command_1: 1,
            command_2: 9,
        }
    }

    pub fn set_joystick_value(&mut self, message: &Message) {
        if message.command <= 1 {
            self.command_1 = message.command
        } else if message.command > 1 && message.command < 10 && message.command != 8 {
            self.command_2 = message.command
        }
    }

    pub fn check_joystick(&self) -> bool {
        send_bytes(
            format!(
                " Lift {} and  movement {} \n",
                self.command_1, self.command_2
            )
            .as_bytes(),
        );
        if self.command_1 == LIFT_NEUTRAL && self.command_2 == NEUTRAL {
            send_bytes(
                format!(
                    "The command in check_joystick for Lift {} and  movement {} \n",
                    self.command_1, self.command_2
                )
                .as_bytes(),
            );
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
            last_yaw: 0.0,
        }
    }

    ///change state based on input
    pub fn process_input(
        &mut self,
        message: &Message,
        joystick: &Joystick,
        ypr: &YawPitchRoll,
        pid_yaw: &mut PID,
        pid_full: &mut PID,
    ) {
        if self.current_mode == States::Manual {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                // KB_SAFE_MODE => States::Safe,
                // CALIBRATION_MODE => States::Calibration,
                // YAW_CONTROLLED_MODE => States::YawControl,
                // FULL_CONTROL_MODE => States::FullControl,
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
                            format!(
                                "Switching to manual mode: LIFT: {} and Movement: {} \n",
                                joystick.command_1, joystick.command_2
                            )
                            .as_bytes(),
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
                            format!(
                                "Switching to yaw control mode: LIFT: {} and Movement: {} \n",
                                joystick.command_1, joystick.command_2
                            )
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
                            format!(
                                "Switching to full control mode: LIFT: {} and Movement: {} \n",
                                joystick.command_1, joystick.command_2
                            )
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
                            format!("Switching to raw mode: {}\n", joystick.command_1,).as_bytes(),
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
                _ => States::Calibration,
            }
        } else if self.current_mode == States::YawControl {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                // MANUAL_MODE => States::Manual,
                KP_CONST_PLUS => {
                    pid_yaw.kp += I32F6::from_num(1);
                    States::YawControl
                }
                KP_CONST_MINUS => {
                    if pid_yaw.kp > 0 {
                        pid_yaw.kp -= I32F6::from_num(1);
                    }
                    States::YawControl
                }
                KD_CONST_PLUS => {
                    pid_yaw.kd += I32F6::from_num(1);
                    States::YawControl
                }
                KD_CONST_MINUS => {
                    if pid_yaw.kd > 0 {
                        pid_yaw.kd -= I32F6::from_num(1);
                    }
                    States::YawControl
                }
                KI_CONST_PLUS => {
                    pid_yaw.ki += I32F6::from_num(1);
                    States::YawControl
                }
                KI_CONST_MINUS => {
                    if pid_yaw.ki > 0 {
                        pid_yaw.ki -= I32F6::from_num(1);
                    }
                    States::YawControl
                }
                _ => States::YawControl,
            }
        } else if self.current_mode == States::FullControl {
            self.current_mode = match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                // MANUAL_MODE => States::Manual,
                KP_CONST_PLUS => {
                    pid_full.kp += I32F6::from_num(1);
                    States::FullControl
                }
                KP_CONST_MINUS => {
                    if pid_full.kp > 0 {
                        pid_full.kp -= I32F6::from_num(1);
                    }
                    States::FullControl
                }
                KD_CONST_PLUS => {
                    pid_full.kd += I32F6::from_num(1);
                    States::FullControl
                }
                KD_CONST_MINUS => {
                    if pid_full.kd > 0 {
                        pid_full.kd -= I32F6::from_num(1);
                    }
                    States::FullControl
                }
                KI_CONST_PLUS => {
                    pid_full.ki += I32F6::from_num(1);
                    States::FullControl
                }
                KI_CONST_MINUS => {
                    if pid_full.ki > 0 {
                        pid_full.ki -= I32F6::from_num(1);
                    }
                    States::FullControl
                }
                _ => States::FullControl,
            }
        }

        if message.command == NO_JOYSTICK_CONNECTED {
            self.current_mode = States::Panic;
        }

        self.process_state(message, ypr, joystick, pid_yaw, pid_full);
    }

    ///call the corresponding fn based on current state
    pub fn process_state(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        joystick: &Joystick,
        pid_yaw: &mut PID,
        pid_full: &mut PID,
    ) {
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

            States::YawControl => self.handle_yaw_control_mode(&message, &ypr, pid_yaw),
            States::FullControl => {
                self.handle_full_control_mode(&message, &ypr, joystick, pid_yaw, pid_full)
            }
            States::RawSensing => {
                self.handle_raw_sensing_mode(&message, &ypr, &joystick, pid_yaw, pid_full)
            }
            States::ReadLogs => self.handle_log_mode(),



            _ => {}
        }
    }

    pub fn handle_manual_mode(&mut self, message: &Message) -> [u16; 4] {
        // Problem with this technique is when we drop the joystick fast to the neutral possition this will not work and probeblmy create many problems
        match message.command {
            // Joystick commands
            LIFT_UP | LIFT_NEUTRAL => {
                let lift = message.value as i16;
                self.joystick_yprl.lift = if lift.abs() < 50 { 0 } else { lift };
            }
            NEUTRAL => {
                self.joystick_yprl.yaw = 0;
                self.joystick_yprl.pitch = 0;
                self.joystick_yprl.roll = 0;
            }
            PITCH_UP | PITCH_DOWN => {
                let pitch = message.value as i16;
                self.joystick_yprl.pitch = if pitch.abs() < 50 {
                    0
                } else if pitch > 0 {
                    pitch + 50
                } else {
                    pitch - 50
                };
            }
            ROLL_LEFT | ROLL_RIGHT => {
                let roll = message.value as i16;
                self.joystick_yprl.roll = if roll.abs() < 50 {
                    0
                } else if roll > 0 {
                    roll - 50
                } else {
                    roll + 50
                };
            }
            YAW_LEFT | YAW_RIGHT => {
                let yaw = message.value as i16;
                self.joystick_yprl.yaw = if yaw.abs() < 50 {
                    0
                } else if yaw > 0 {
                    yaw - 50
                } else {
                    yaw + 50
                };
            }

            // Keyboard commands: add the value to the existing stored value.
            KB_TRIM_THROTTLE_UP | KB_TRIM_THROTTLE_DOWN => {
                self.keyboard_trim_yprl.lift += message.value;
            }
            KB_TRIM_PITCH_UP | KB_TRIM_PITCH_DOWN => {
                self.keyboard_trim_yprl.pitch += message.value;
            }
            KB_TRIM_ROLL_LEFT | KB_TRIM_ROLL_RIGHT => {
                self.keyboard_trim_yprl.roll += message.value;
            }
            KB_TRIM_YAW_LEFT | KB_TRIM_YAW_RIGHT => {
                self.keyboard_trim_yprl.yaw += message.value;
            }
            _ => {}
        }

        let combined_yprl = YawPitchRollLift {
            yaw: self.joystick_yprl.yaw + self.keyboard_trim_yprl.yaw,
            pitch: self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
            roll: self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
            lift: if self.joystick_yprl.lift > 0 {
                self.joystick_yprl.lift + self.keyboard_trim_yprl.lift
            } else {
                0
            },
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
            // unsafe{
            // send_bytes(b"In safe mode\n");
            // let mut byte_buffer = [0u8];
            // loop{
            //     let read_val=flash::flash_read_bytes(FLASH_READ_INDEX, &mut byte_buffer);
            //     send_bytes(format!("flash data {:?} ", byte_buffer).as_bytes());
            //     if FLASH_INDEX==FLASH_READ_INDEX{
            //         break;
            //     }
            //     FLASH_READ_INDEX+=24;

            // }
            //     // flash::flash_read_byte(address)
            // }
        }
    }

    pub fn handle_log_mode(&mut self) {
        if self.current_mode == States::Safe {
            send_bytes(b"Reading log data \n");
            self.handle_safe_mode();;
            unsafe{
            send_bytes(b"In safe mode\n");
            let mut byte_buffer = [0u8];
            loop{
                let read_val=flash::flash_read_bytes(FLASH_READ_INDEX, &mut byte_buffer);
                send_bytes(format!("flash data {:?} ", byte_buffer).as_bytes());
                if FLASH_INDEX==FLASH_READ_INDEX{
                    break;
                }
                FLASH_READ_INDEX+=24;

            }
            send_bytes(b"Reading done \n");

                // flash::flash_read_byte(address)
            }
        }
    }

    pub fn handle_panic_mode(&mut self, message: &Message) {
        if self.last_message != *message || self.ack > 50 {
            send_bytes(b"Entering Panic Mode\n");
            send_bytes(format!("State: Panic\n").as_bytes());
            Red.on(); // Turn on the red light when entering panic mode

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
            Red.off();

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

            send_bytes(b"Calibration done!\n");
            self.last_message = message.clone();
        }
    }

    pub fn handle_yaw_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut PID,
    ) {
        //set joystick_yprl values in drone struct - same as manual mode
        let _ = self.handle_manual_mode(message);

        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000.0; //multiply with scale to get it in range -20/20
        let desired_yaw_rate = self.joystick_yprl.yaw / 10; //scale yaw values from -200/200 -> -20/20

        // get the correction value from PID controller and add that to the motor values + ensure motor values are between 180-500
        let yaw_correction =
            pid_yaw.pid_correction(desired_yaw_rate as f32, current_yaw_rate) as i16;

        let motors = compute_motor_values(
            self.joystick_yprl.yaw + yaw_correction,
            self.joystick_yprl.pitch,
            self.joystick_yprl.roll,
            self.joystick_yprl.lift,
        );

        let error = desired_yaw_rate - current_yaw_rate as i16;
        send_bytes(format!("Error: {}\tYaw correction: {}\n", error, yaw_correction).as_bytes());

        set_motors(motors)
    }

    pub fn handle_full_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        joystick: &Joystick,
        pid_yaw: &mut PID,
        pid_full: &mut PID,
    ) {
        //calculate motor values from joystick input - same as manual mode
        let mut motors = self.handle_manual_mode(message);

        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000.0; //multiply with scale to get it in range -20/20
        let desired_yaw_rate = self.joystick_yprl.yaw / 10; //scale yaw values from -200/200 -> -20/20

        //get the correction value from PID controller and add that to the motor values + ensure motor values are between 180-500
        let yaw_correction =
            pid_yaw.pid_correction(desired_yaw_rate as f32, current_yaw_rate) as i16;
        let pitch_correction = pid_full.pid_correction(self.ypr_setpoint.pitch, ypr.pitch) as i16;
        let roll_correction = pid_full.pid_correction(self.ypr_setpoint.roll, ypr.roll) as i16;

        // let motors = compute_motor_values(self.joystick_yprl.yaw + yaw_correction,self.joystick_yprl.pitch + pitch_correction,self.joystick_yprl.roll + roll_correction, self.joystick_yprl.lift);
        send_bytes(
            format!(
                "Yaw correction: {}\tPitch correction: {}\tRoll correction: {}\n",
                yaw_correction, pitch_correction, roll_correction
            )
            .as_bytes(),
        );

        //pitch and roll correction values are applied only when the joystick pitch and roll is 0
        if self.joystick_yprl.pitch == 0 && self.joystick_yprl.roll == 0 {
            motors = compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction,
                pitch_correction,
                roll_correction,
                self.joystick_yprl.lift,
            );
        } else {
            motors = compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction,
                self.joystick_yprl.pitch,
                self.joystick_yprl.roll,
                self.joystick_yprl.lift,
            );
        }
        unsafe {
            let buffer: [f32; 6] = [ypr.yaw as f32, ypr.pitch as f32, ypr.roll as f32, ypr.yaw as f32, ypr.pitch as f32, ypr.roll as f32];
            let mut byte_buffer = [0u8; 24]; // 6 * 4 bytes each
            for i in 0..6 {
                byte_buffer[i * 4..(i + 1) * 4].copy_from_slice(&buffer[i].to_ne_bytes());
            }
            flash::flash_write_bytes(FLASH_INDEX, &byte_buffer).unwrap();
            // flash::flash_write_bytes(FLASH_INDEX, &buffer).unwrap();

            // let buffer=[ypr.yaw as f32];
            // let buffer =ypr.yaw as u8;
            // let mut byte_buffer=[]
            // flash::flash_write_byte(FLASH_INDEX,buffer);

            FLASH_INDEX += 24; //unsafe 
        }
        set_motors(motors)
    }

    pub fn get_yaw_rate(&mut self, ypr: &YawPitchRoll) -> f32 {
        let dt = 10.0;
        let yaw_rate = (ypr.yaw - self.last_yaw) / dt;
        self.last_yaw = ypr.yaw;
        yaw_rate
    }

    pub fn handle_raw_sensing_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        _joystick: &Joystick,
        pid_yaw: &mut PID,
        pid_full: &mut PID,
    ) {
        send_bytes(b"Raw Mode\n");
        let mut motors = self.handle_manual_mode(message);

        let now_val = Instant::now();

        let dt = now_val.duration_since(self.last_update).as_millis() as f32;
        self.last_update = now_val; // Update timestamp

        // Read raw accelerometer and gyroscope data
        let (accel, gyro) = read_raw().unwrap();

        let yaw_acc = accel.z;
        let pitch_acc = accel.x;
        let roll_acc = accel.y;

        let yaw_g = gyro.z;
        let pitch_g = gyro.x;
        let roll_g = gyro.y;

        // todo: flash memory stuff
        // unsafe {
        //     let buffer: [f32; 6] = [yaw_acc as f32, pitch_acc as f32, roll_acc as f32, yaw_g as f32, pitch_g as f32, roll_g as f32];
        //     let mut byte_buffer = [0u8; 24]; // 6 * 4 bytes each
        //     for i in 0..6 {
        //         byte_buffer[i * 4..(i + 1) * 4].copy_from_slice(&buffer[i].to_ne_bytes());
        //     }
        //     flash::flash_write_bytes(FLASH_INDEX, &byte_buffer).unwrap();
        //     FLASH_INDEX += 24; //unsafe 
        // }

        let yaw_rate_rads = (gyro.z as f32 / 16.4) * (PI / 180.0);
        let pitch_rate_rads = (gyro.x as f32 / 16.4) * (PI / 180.0);
        let roll_rate_rads = (gyro.y as f32 / 16.4) * (PI / 180.0);

        let (mut yaw_angle, mut pitch_angle, mut roll_angle) = self.get_ypr_angles(
            pitch_acc as f32,
            roll_acc as f32,
            yaw_acc as f32,
            yaw_g as f32,
            dt,
        );

        // send_bytes(
        //     format!(
        //         "Yaw raw angle: {}\tPitch raw angle: {}\tRoll raw angle: {}\n",
        //         yaw_angle, pitch_angle, roll_angle
        //     )
        //     .as_bytes(),
        // );

        // yaw_angle=yaw_angle;
        // roll_angle = roll_angle / I32F6::from_num(10);

        yaw_angle = self.yaw_kf.update(yaw_angle, yaw_rate_rads, dt);
        pitch_angle = self.pitch_kf.update(pitch_angle, pitch_rate_rads, dt);
        roll_angle = self.roll_kf.update(roll_angle, roll_rate_rads, dt);

        let desired_yaw_rate = self.joystick_yprl.yaw / 10; //scale yaw values from -200/200 -> -20/20
        let current_yaw_rate = self.get_yaw_angle_rate(yaw_angle, dt) / 10000.0; //multiply with scale to get it in range -20/20

        //   * I32F6::from_num(10000.0); //multiply with scale to get it in range -20/20

        // send_bytes(format!(
        //     "Raw measured: Yaw : {} Pitch : {} Roll : {}\n"
        //     ,yaw_angle, pitch_angle, roll_angle,
        // ).as_bytes());

        send_bytes(format!(
            "Raw measured: Yaw : {} Pitch : {} Roll : {}\n"
            ,yaw_angle, pitch_angle, roll_angle,
        ).as_bytes());


        // send_bytes(
        //     format!(
        //         "Yaw filter angle: {}\tPitch filter angle: {}\tRoll filter angle: {}\n",
        //         yaw_angle, pitch_angle, roll_angle
        //     )
        //     .as_bytes(),
        // );
        send_bytes(format!(
            "dmp: Yaw : {} Pitch : {} Roll : {}\n"
            ,ypr.yaw, ypr.pitch, ypr.roll,
        ).as_bytes());


        let yaw_correction =
            pid_yaw.pid_correction(desired_yaw_rate as f32, current_yaw_rate) as i16;
        let pitch_correction = pid_full.pid_correction(self.ypr_setpoint.pitch, pitch_angle) as i16;
        let roll_correction = pid_full.pid_correction(self.ypr_setpoint.roll, roll_angle) as i16;

        if self.joystick_yprl.pitch == 0 && self.joystick_yprl.roll == 0 {
            motors = compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction,
                pitch_correction,
                roll_correction,
                self.joystick_yprl.lift,
            );
        } else {
            motors = compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction as i16,
                self.joystick_yprl.pitch,
                self.joystick_yprl.roll,
                self.joystick_yprl.lift,
            );
        }

        // send_bytes(format!(
        //     "Raw Acc: Yaw Acc: {} Pitch Acc: {} Roll Acc: {} | Yaw Gyro: {} Pitch Gyro: {} Roll Gyro: {}\n",
        //     yaw_acc, pitch_acc, roll_acc, yaw_g, pitch_g, roll_g
        // ).as_bytes());

        send_bytes(
            format!(
                "Yaw correction: {}\tPitch correction: {}\tRoll correction: {}\n",
                yaw_correction, pitch_correction, roll_correction
            )
            .as_bytes(),
        );

        set_motors(motors)
    }

    pub fn get_yaw_angle_rate(&mut self, yaw: f32, dt: f32) -> f32 {
        // let dt = I32F6::from_num(10);
        if dt == 0.0 {
            return 0.0; // Avoid division by zero
        }
        // let last_yaw_fpa = I32F6::from_num(self.last_yaw);
        // let yaw_rate = (I32F6::from_num(yaw) - (last_yaw_fpa)) / dt;
        let yaw_rate = (yaw - self.last_yaw) / dt;
        self.last_yaw = yaw;
        yaw_rate
    }

    pub fn get_ypr_angles(
        &mut self,
        accel_x: f32,
        accel_y: f32,
        accel_z: f32,
        gyro_z: f32,
        dt: f32,
    ) -> (f32, f32, f32) {
        let yaw_angle = gyro_z * dt * 5.0; //todo: check yaw

        let pitch_angle = micromath::F32Ext::atan2(
            -accel_x,
            micromath::F32Ext::sqrt(accel_y * accel_y + accel_z * accel_z),
        );
        let roll_angle = micromath::F32Ext::atan2(accel_y, accel_z);
        // (pitch, roll)
        // let yaw_angle  =prev_yaw + (gyro_z * dt);

        // (I32F6::from_num(yaw_angle), I32F6::from_num(pitch_angle), I32F6::from_num(roll_angle))
        (yaw_angle, pitch_angle, roll_angle)
    }
}

fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    const OFFSET: u16 = 0;
    let mut motors = [0; 4];

    let lift = adjust_throttle(lift);
    let ypr_max = get_ypr_max(lift);

    let pitch = adjust_input(pitch, ypr_max);
    let yaw = adjust_input(yaw, ypr_max);
    let roll = adjust_input(roll, ypr_max);

    if lift >= 180 {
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
    value.clamp(0, 500)
}

fn get_ypr_max(lift: i16) -> i16 {
    let mut ypr_max = 0; //ensure motor values are between 200-400
    if lift > 340 {
        ypr_max = 500 - lift;
    } else {
        ypr_max = lift - 180;
    }
    ypr_max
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
