#![no_std]
extern crate alloc;

use crate::butterworth_filter::ButterWorthFilter;
use crate::comms::{send_bytes_serialized, Message};
use crate::kalman_filter::KalmanFilter;
use crate::pid::{I64F34, Pid};
use crate::yaw_pitch_roll::{YawPitchRoll, YawPitchRollLift};
use crate::{constant::*, pid};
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
use tudelft_quadrupel::mpu::read_raw;
use tudelft_quadrupel::time::{assembly_delay, Instant};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick};

static mut FLASH_INDEX: u32 = 0x000000; // Start address
static mut FLASH_READ_INDEX: u32 = 0x000000; // Start read address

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

pub struct Joystick {
    command_1: i16,
    command_2: i16,
}

impl Joystick {
    pub fn new() -> Joystick {
        Joystick { command_1: 1, command_2: 9}
    }

    pub fn set_joystick_value(&mut self, message: &Message) {
        if message.command <= 1 {
            self.command_1 = message.command
        } else if  message.command > 1 && message.command < 10 && message.command != 8 {
            self.command_2 = message.command
        }
    }

    pub fn check_joystick(&self) -> bool {
        // send_bytes_serialized(format!(" Lift {} and  movement {} \n", self.command_1, self.command_2).as_bytes());
        if self.command_1 == LIFT_NEUTRAL && self.command_2 == NEUTRAL {
            // send_bytes_serialized(format!("The command in check_joystick for Lift {} and  movement {} \n", self.command_1, self.command_2).as_bytes());
            false 
        }
        else { true }
    }
}



pub struct DroneMode {
    pub current_mode: States,
    pub last_message: Message,
    pub ypr_setpoint: YawPitchRoll,
    pub pressure_setpoint: u32,
    pub joystick_yprl: YawPitchRollLift,
    pub keyboard_trim_yprl: YawPitchRollLift,
    pub ack: i16,
    pub last_yaw: f32,
    pub bat: u16,
    pub last_dtt: f32,
    pub yaw_bw: ButterWorthFilter,
    pub pitch_bw: ButterWorthFilter,
    pub roll_bw: ButterWorthFilter,
    pub print_accum_ms: f32,
    pub yaw_kf: KalmanFilter,
    pub pitch_kf: KalmanFilter,
    pub roll_kf: KalmanFilter,
    pub previous_mode: Option<States>,
    pub vertical_velocity: f32,
    pub estimated_height: f32,
    pub height_setpoint: f32,
    pub last_accel_z: f32,
    pub accel_bias: f32,
    pub pressure_bw: ButterWorthFilter,

}

impl DroneMode {
    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
            last_message: Message::new(),
            // ypr_setpoint: YawPitchRoll {yaw: I64F34::from_num(0.0), pitch: I64F34::from_num(0.0), roll: I64F34::from_num(0.0)},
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
            last_yaw: 0.0,
            bat: 0,
            last_dtt: 10.0,
            yaw_bw: ButterWorthFilter::new(2.0),
            pitch_bw: ButterWorthFilter::new(2.0),
            roll_bw: ButterWorthFilter::new(2.0),
            print_accum_ms: 0.0,
            previous_mode: None,
            vertical_velocity: 0.0,
            estimated_height: 0.0,
            height_setpoint: 0.0,
            last_accel_z: 0.0,
            accel_bias: 0.0,
            pressure_bw: ButterWorthFilter::new(0.5),
        }
    }

    ///change state based on input
    pub fn process_input(
        &mut self,
        message: &Message,
        joystick: &Joystick,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
        pid_yaw_raw: &mut Pid,
        pid_pitch_raw: &mut Pid,
        pid_roll_raw: &mut Pid,
    ) {
        // Helper closure to try switching modes requiring the joystick to be neutral.
        let try_switch_mode = |target_state: States, mode_msg: &str| -> States {
            if joystick.check_joystick() {
                send_bytes_serialized("Cannot switch as joystick is not in neutral \n".to_string().as_bytes());
                States::Safe
            } else {
                send_bytes_serialized(mode_msg.to_string().as_bytes());
                target_state
            }
        };

        self.current_mode = match self.current_mode {
            States::Manual => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                _ => States::Manual,
            },
            States::Safe => match message.command {
                MANUAL_MODE => try_switch_mode(States::Manual, "Switching to manual mode:\n"),
                KB_PANIC_MODE => States::Panic,
                CALIBRATION_MODE => {
                    States::Calibration
                }
                READ_LOGS => States::ReadLogs,
                // For these modes, set the pending_mode and then switch to Calibration.
                YAW_CONTROLLED_MODE => {
                    try_switch_mode(States::YawControl, "Switching to calibration mode for YawControl:\n")
                }
                FULL_CONTROL_MODE => {
                    try_switch_mode(States::FullControl, "Switching to calibration mode for FullControl:\n")
                }
                RAW_SENSING_MODE => {
                    try_switch_mode(States::RawSensing, "Switching to calibration mode for RawSensing:\n")
                }
                HEIGHT_CONTROL_MODE => {
                    if matches!(self.current_mode, States::FullControl | States::RawSensing) {
                        self.previous_mode = Some(self.current_mode);
                        States::HeightControl
                    } else {
                        send_bytes_serialized(b"Can only enter HeightControl from FullControl or RawSensing\n");
                        self.current_mode
                    }
                }
                _ => States::Safe,

            },
            States::Calibration => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => {
                    States::Safe
                }
                _ => States::Calibration,
            },
            States::YawControl => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                KP_CONST_PLUS | KB_TRIM_YAW_CONTROL_P_UP => {
                    pid_yaw.kp += I64F34::from_num(1);
                    States::YawControl
                }
                KP_CONST_MINUS | KB_TRIM_YAW_CONTROL_P_DOWN => {
                    if pid_yaw.kp > 0 {
                        pid_yaw.kp -= I64F34::from_num(1);
                    }
                    States::YawControl
                }
                KD_CONST_PLUS => {
                    pid_yaw.kd += I64F34::from_num(1);
                    States::YawControl
                }
                KD_CONST_MINUS => {
                    if pid_yaw.kd > 0 {
                        pid_yaw.kd -= I64F34::from_num(1);
                    }
                    States::YawControl
                }
                KI_CONST_PLUS => {
                    pid_yaw.ki += I64F34::from_num(1);
                    States::YawControl
                }
                KI_CONST_MINUS => {
                    if pid_yaw.ki > 0 {
                        pid_yaw.ki -= I64F34::from_num(1);
                    }
                    States::YawControl
                }
                _ => States::YawControl,
            },

            States::FullControl => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                HEIGHT_CONTROL_MODE => {
                    self.height_setpoint = read_pressure() as f32;
                    self.previous_mode = Some(States::FullControl);
                    States::HeightControl
                }
                KP_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_P_UP => {
                    pid_pitch.kp += I64F34::from_num(1);
                    pid_roll.kp += I64F34::from_num(1);
                    States::FullControl
                }
                KP_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN => {
                    if pid_pitch.kp > 0 {
                        pid_pitch.kp -= I64F34::from_num(1);
                    }
                    if pid_roll.kp > 0 {
                        pid_roll.kp -= I64F34::from_num(1);
                    }
                    States::FullControl
                }
                KD_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_D_UP => {
                    pid_pitch.kd += I64F34::from_num(1);
                    pid_roll.kd += I64F34::from_num(1);
                    States::FullControl
                }
                KD_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN => {
                    if pid_pitch.kd > 0 {
                        pid_pitch.kd -= I64F34::from_num(1);
                    }
                    if pid_roll.kd > 0 {
                        pid_roll.kd -= I64F34::from_num(1);
                    }
                    States::FullControl
                }
                KI_CONST_PLUS => {
                    pid_pitch.ki += I64F34::from_num(1);
                    pid_roll.ki += I64F34::from_num(1);
                    States::FullControl
                }
                KI_CONST_MINUS => {
                    if pid_pitch.ki > 0 {
                        pid_pitch.ki -= I64F34::from_num(1);
                    }
                    if pid_roll.ki > 0 {
                        pid_roll.ki -= I64F34::from_num(1);
                    }
                    States::FullControl
                }
                _ => States::FullControl,
            },

            States::HeightControl => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                MANUAL_MODE => States::Manual,
                KP_CONST_PLUS => {
                    pid_height.kp += I64F34::from_num(1);
                    States::HeightControl
                }
                KP_CONST_MINUS => {
                    if pid_height.kp > 0 {
                        pid_height.kp -= I64F34::from_num(1);
                    }
                    States::HeightControl
                }
                KD_CONST_PLUS => {
                    pid_height.kd += I64F34::from_num(1);
                    States::HeightControl
                }
                KD_CONST_MINUS => {
                    if pid_height.kd > 0 {
                        pid_height.kd -= I64F34::from_num(1);
                    }
                    States::HeightControl
                }
                KI_CONST_PLUS => {
                    pid_height.ki += I64F34::from_num(1);
                    States::HeightControl
                }
                KI_CONST_MINUS => {
                    if pid_height.ki > 0 {
                        pid_height.ki -= I64F34::from_num(1);
                    }
                    States::HeightControl
                }
                _ => States::HeightControl,
            },

            States::RawSensing => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                HEIGHT_CONTROL_MODE => {
                    self.height_setpoint = read_pressure() as f32;
                    self.previous_mode = Some(States::RawSensing);
                    States::HeightControl
                }
                KP_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_P_UP => {
                    pid_pitch_raw.kp += I64F34::from_num(1);
                    pid_roll_raw.kp += I64F34::from_num(1);
                    States::RawSensing
                }
                KP_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN => {
                    if pid_pitch_raw.kp > 0 {
                        pid_pitch_raw.kp -= I64F34::from_num(1);
                    }
                    if pid_roll_raw.kp > 0 {
                        pid_roll_raw.kp -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                KD_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_D_UP => {
                    pid_pitch_raw.kd += I64F34::from_num(1);
                    pid_roll_raw.kd += I64F34::from_num(1);
                    States::RawSensing
                }
                KD_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN => {
                    if pid_pitch_raw.kd > 0 {
                        pid_pitch_raw.kd -= I64F34::from_num(1);
                    }
                    if pid_roll_raw.kd > 0 {
                        pid_roll_raw.kd -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                KI_CONST_PLUS => {
                    pid_pitch_raw.ki += I64F34::from_num(1);
                    pid_roll_raw.ki += I64F34::from_num(1);
                    States::RawSensing
                }
                KI_CONST_MINUS => {
                    if pid_pitch_raw.ki > 0 {
                        pid_pitch_raw.ki -= I64F34::from_num(1);
                    }
                    if pid_roll_raw.ki > 0 {
                        pid_roll_raw.ki -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                _ => States::RawSensing,
            },

            States::ReadLogs => match message.command {
                EXIT | KB_PANIC_MODE => States::Panic,
                KB_SAFE_MODE => States::Safe,
                _ => States::ReadLogs,
            },

            States::Panic => States::Panic,
        };

        // Override state if no joystick is connected.
        if message.command == NO_JOYSTICK_CONNECTED {
            self.current_mode = States::Panic;
        }

        self.process_state(message, ypr, pid_yaw, pid_pitch, pid_roll, pid_height,pid_yaw_raw, pid_pitch_raw, pid_roll_raw);
    }

    
    ///call the corresponding fn based on current state
    pub fn process_state(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
        pid_yaw_raw: &mut Pid,
        pid_pitch_raw: &mut Pid,
        pid_roll_raw: &mut Pid,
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
            States::YawControl => self.handle_yaw_control_mode(message, ypr, pid_yaw),
            States::FullControl => self.handle_full_control_mode(message, ypr, pid_yaw, pid_pitch, pid_roll),
            States::RawSensing => self.handle_raw_sensing_mode(message, ypr, pid_yaw_raw, pid_pitch_raw, pid_roll_raw),
            States::ReadLogs => self.handle_log_mode(),


            States::HeightControl => self.handle_height_control_mode(&message, &ypr, pid_yaw, pid_pitch, pid_roll, pid_height),

            _ => {}
        }
    }

    pub fn handle_manual_mode(&mut self, message: &Message) -> [u16; 4] {
        match message.command {
            // Joystick commands
            LIFT_UP | LIFT_NEUTRAL => {
                let lift = message.value;
                self.joystick_yprl.lift = if lift.abs() < 25 { 0 } else { lift };
            }

            NEUTRAL => {
                self.joystick_yprl.yaw = 0;
                self.joystick_yprl.pitch = 0;
                self.joystick_yprl.roll = 0;
            }
            PITCH_UP | PITCH_DOWN => {
                let pitch = message.value;
                self.joystick_yprl.pitch = if pitch.abs() < 25 {
                    0
                } else if pitch > 0 {
                    ((pitch + 25) * 2 ) / 9
                } else {
                    ((pitch - 25) * 2 ) / 9
                };
            }
            ROLL_LEFT | ROLL_RIGHT => {
                let roll = message.value;
                self.joystick_yprl.roll = if roll.abs() < 25 {
                    0
                } else if roll > 0 {
                    ((roll + 25) * 2) / 9
                } else {
                    ((roll - 25) * 2) / 9
                };
            }
            YAW_LEFT | YAW_RIGHT => {
                let yaw = message.value;
                self.joystick_yprl.yaw = if yaw.abs() < 25 {
                    0
                } else if yaw > 0 {
                    ((yaw + 25) * 2) / 10
                } else {
                    ((yaw - 25) * 2) / 10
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

        compute_motor_values(
            combined_yprl.yaw,
            combined_yprl.pitch,
            combined_yprl.roll,
            combined_yprl.lift,
        )

    }

    pub fn handle_safe_mode(&mut self) {
        if self.current_mode == States::Safe {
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
        }
    }

    pub fn handle_log_mode(&mut self) {
        if self.current_mode == States::ReadLogs {
            // send_bytes_serialized(b"Reading log data \n");
            unsafe {
                let mut byte_buffer: [u8; 8] = [0u8; 8];
                loop {
                    let _read_val = flash::flash_read_bytes(FLASH_READ_INDEX, &mut byte_buffer);
                    // send_bytes_serialized(format!("flash data {:?} ", byte_buffer).as_bytes());
                    if FLASH_INDEX <= FLASH_READ_INDEX {
                        break;
                    }
                    FLASH_READ_INDEX += 8;
                }

                // send_bytes_serialized(b"Reading done \n");
                // send_bytes_serialized(b"Flash erased \n");
                // flash::flash_read_byte(address)
            }
            let _read_val = flash::flash_chip_erase();
            self.current_mode = States::Safe;
            self.handle_safe_mode();
        }
    }

    pub fn handle_panic_mode(&mut self, message: &Message) {
        if self.last_message != *message || self.ack > 55 || self.bat < 1100 {
            send_bytes_serialized(format!("State: Panic\n").to_string().as_bytes());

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
                send_bytes_serialized(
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
            let (accel, _) = read_raw().unwrap();
            self.accel_bias = accel.z as f32 - 9.81;

            self.ypr_setpoint = *ypr;
            self.last_yaw = self.ypr_setpoint.yaw;

            send_bytes_serialized(
                format!(
                    "Setpoints saved - YPR: {} {} {}, AccBias: {:.2}\n",
                    self.ypr_setpoint.yaw.to_degrees(),
                    self.ypr_setpoint.pitch.to_degrees(),
                    self.ypr_setpoint.roll.to_degrees(),
                    self.accel_bias
                )
                    .as_bytes(),
            );

            self.last_message = message.clone();
        }
    }


    pub fn handle_yaw_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
    ) {
        // set joystick_yprl values in drone struct - same as manual mode
        let _ = self.handle_manual_mode(message);

        let current_yaw_rate = I64F34::from_num(self.get_yaw_rate(ypr) * 10000.0);
        let desired_yaw_rate = I64F34::from_num(self.joystick_yprl.yaw / 10); //scale yaw values from -200/200 -> -20/20

        // get the correction value from PID controller and add that to the motor values + ensure motor values are between 180-500
        let yaw_correction = 
            pid_yaw.pid_correction(desired_yaw_rate, current_yaw_rate, self.last_dtt) as i16;

        let motors = compute_motor_values(
            self.joystick_yprl.yaw + yaw_correction,
            self.joystick_yprl.pitch,
            self.joystick_yprl.roll,
            self.joystick_yprl.lift,
        );
        

        let error = desired_yaw_rate - current_yaw_rate;
        // Accumulate dt (assumed to be in milliseconds) and print every 100 ms.
        self.print_accum_ms += self.last_dtt;
        if self.print_accum_ms >= 100.0 {
            send_bytes_serialized(
                format!("Error: {} \tYaw correction: {} \n", error, yaw_correction).as_bytes(),
            );
            // Reset the accumulator after printing.
            self.print_accum_ms = 0.0;
        }

        // send_bytes_serialized(format!("Yaw - 0: {}, 1: {}, 2: {}, 3: {} \n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
        set_motors(motors)
    }

    pub fn handle_full_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
    ) {
        // Calculate motor values from joystick input (same as manual mode)
        let _ = self.handle_manual_mode(message);
    
        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000.0;
        let desired_yaw_rate = (self.joystick_yprl.yaw / 10) as f64;
    
        // Get PID corrections
        let yaw_correction = 
        pid_yaw.pid_correction(I64F34::from_num(desired_yaw_rate), I64F34::from_num(current_yaw_rate), self.last_dtt) as i16;
        let pitch_correction = 
            pid_pitch.pid_correction(I64F34::from_num(self.ypr_setpoint.pitch), I64F34::from_num(ypr.pitch), self.last_dtt) as i16;
        let roll_correction = 
            pid_roll.pid_correction(I64F34::from_num(self.ypr_setpoint.roll), I64F34::from_num(ypr.roll), self.last_dtt) as i16;
    
        // Accumulate dt (assumed to be in milliseconds) and print every 100 ms.
        // self.print_accum_ms += self.last_dtt;
        // if self.print_accum_ms >= 200.0 {
        //     send_bytes_serialized(
        //         format!(
        //             "Yaw correction: {}\tPitch correction: {}\tRoll correction: {}\n",
        //             yaw_correction, pitch_correction, roll_correction
        //         )
        //         .as_bytes(),
        //     );
        //     // Reset the accumulator after printing.
        //     self.print_accum_ms = 0.0;
        // }
    
        // Declare motors before using
        let mut motors: [u16; 4];
    
        // Apply corrections only when joystick pitch & roll are zero
        if self.joystick_yprl.pitch == 0 && self.joystick_yprl.roll == 0 {
            motors = compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction,
                pitch_correction + self.keyboard_trim_yprl.pitch,
                roll_correction + self.keyboard_trim_yprl.roll,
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
    
        // Apply motor values
        set_motors(motors);
    }
    
    
    // Change get_yaw_rate so it uses the dt provided by the control loop.
    pub fn get_yaw_rate(&mut self, ypr: &YawPitchRoll) -> f32 {
        // use the dt provided from the control loop (last_dtt)
        let dt = self.last_dtt;
        // send_bytes_serialized(format!("Dtt {} - \n", dt).as_bytes());
        (ypr.yaw - self.last_yaw) / dt
    }

    pub fn handle_height_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
    ) {
        
        if self.joystick_yprl.lift.abs() > 0 {
            if let Some(prev_mode) = self.previous_mode {
                self.current_mode = prev_mode;
                self.previous_mode = None;
            }
            return;
        }

        let current_pressure = read_pressure() as f32;
        let (accel, _) = read_raw().unwrap();
        let accel_z = accel.z as f32;

        let dt = self.last_dtt;
        let gravity = 9.81;
        let vertical_acc = self.yaw_bw.apply(accel_z) - gravity - self.accel_bias;
        self.vertical_velocity += vertical_acc * dt;
        let accel_height = self.vertical_velocity * dt;

        let alpha = 0.90;
        let raw_height_error = self.pressure_bw.apply(current_pressure) - self.height_setpoint;
        self.estimated_height = alpha * raw_height_error + (1.0 - alpha) * accel_height;

        let mut height_correction = pid_height.pid_correction(
            I64F34::from_num(0.0),
            I64F34::from_num(self.roll_bw.apply(self.estimated_height)),
            dt,
        ) as i16;

        height_correction = height_correction.clamp(-200, 200);

        self.print_accum_ms += dt;
        if self.print_accum_ms >= 100.0 {
            send_bytes_serialized(
                format!(
                    "HeightError: {:.2}cm, Correction: {}\n",
                    self.estimated_height * 100.0,
                    height_correction
                ).as_bytes()
            );
            self.print_accum_ms = 0.0;
        }

        let yaw_rate = self.get_yaw_rate(ypr);
        let filtered_yaw = self.yaw_bw.apply(yaw_rate * 10000.0);
        let yaw_correction = pid_yaw.pid_correction(
            I64F34::from_num(self.joystick_yprl.yaw / 10),
            I64F34::from_num(filtered_yaw),
            dt,
        ) as i16;

        let filtered_pitch = self.pitch_bw.apply(ypr.pitch);
        let pitch_correction = pid_pitch.pid_correction(
            I64F34::from_num(self.ypr_setpoint.pitch),
            I64F34::from_num(filtered_pitch),
            dt,
        ) as i16;

        let filtered_roll = self.roll_bw.apply(ypr.roll);
        let roll_correction = pid_roll.pid_correction(
            I64F34::from_num(self.ypr_setpoint.roll),
            I64F34::from_num(filtered_roll),
            dt,
        ) as i16;

        let motors = compute_motor_values(
            self.joystick_yprl.yaw + yaw_correction,
            self.joystick_yprl.pitch + pitch_correction,
            self.joystick_yprl.roll + roll_correction,
            height_correction,
        );

        set_motors(motors);
    }

    pub fn handle_raw_sensing_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw_raw: &mut Pid,
        pid_pitch_raw: &mut Pid,
        pid_roll_raw: &mut Pid,
    ) {
        // send_bytes_serialized(b"Raw Mode\n");
        let mut motors = self.handle_manual_mode(message);

        // Read raw accelerometer and gyroscope data
        let (accel, gyro) = read_raw().unwrap();

        let yaw_acc = accel.z;
        let pitch_acc = accel.x;
        let roll_acc = accel.y;

        let yaw_g = gyro.z;
        let pitch_g = gyro.x;
        let roll_g = gyro.y;

        // unsafe {
        //     let buffer: [f32; 6] = [
        //         yaw_acc as f32, pitch_acc as f32, roll_acc as f32, 
        //         yaw_g as f32, pitch_g as f32, roll_g as f32
        //     ];
        //     // send_bytes_serialized(format!("****** ya {},pa {},ra {}, yg {}, pg {}, rg {}", yaw_acc, pitch_acc, roll_acc, yaw_g, pitch_g, roll_g).as_bytes());
        //     let mut byte_buffer = [0u8; 24]; // 6 floats * 4 bytes
        
        //     for i in 0..6 {
        //         byte_buffer[i * 4..(i + 1) * 4].copy_from_slice(&buffer[i].to_ne_bytes());
        //     }
        
        //     // Write in 8-byte chunks
        //     for chunk in byte_buffer.chunks(8) {
        //         flash::flash_write_bytes(FLASH_INDEX, chunk).unwrap();
        //         FLASH_INDEX += 8; // Move forward by 8 bytes per write
        //     }
        // }
        

        let yaw_rate_rads = (gyro.z as f32 / 16.4) * (PI / 180.0);
        let pitch_rate_rads = (gyro.x as f32 / 16.4) * (PI / 180.0);
        let roll_rate_rads = (gyro.y as f32 / 16.4) * (PI / 180.0);

        let (mut yaw_angle, mut pitch_angle, mut roll_angle) = self.get_ypr_angles(
            pitch_acc as f32,
            roll_acc as f32,
            yaw_acc as f32,
            yaw_rate_rads ,
            self.last_dtt,
        );

        // let mut yaw_angle=I64F34::from_num(yaw_angle_val);
        // let mut pitch_angle=I64F34::from_num(pitch_angle_val);
        // let mut roll_angle=I64F34::from_num(roll_angle_val);



        yaw_angle = self.
        yaw_kf
        .update(I64F34::from_num(yaw_angle), I64F34::from_num(yaw_rate_rads), I64F34::from_num(self.last_dtt));

        pitch_angle = self
            .pitch_kf
            .update(I64F34::from_num(pitch_angle), I64F34::from_num(pitch_rate_rads), I64F34::from_num(self.last_dtt));
        roll_angle = self
            .roll_kf
            .update(I64F34::from_num(roll_angle), I64F34::from_num(roll_rate_rads), I64F34::from_num(self.last_dtt));

        // let desired_yaw_rate = self.joystick_yprl.yaw/10;
        let desired_yaw_rate = I64F34::from_num(self.joystick_yprl.yaw / 10); //scale yaw values from -200/200 -> -20/20

        let current_yaw_rate = self.get_yaw_angle_rate(yaw_angle) *I64F34::from_num( -10.0);

        let yaw_correction = pid_yaw_raw.pid_correction(
            desired_yaw_rate,
            current_yaw_rate,
            self.last_dtt,
        ) as i16;
        let pitch_correction = 2 * pid_pitch_raw.pid_correction(
            I64F34::from_num(self.ypr_setpoint.pitch),
            pitch_angle,
            self.last_dtt,
        ) as i16;
        let roll_correction = 2 * pid_roll_raw.pid_correction(
            I64F34::from_num(self.ypr_setpoint.roll),
            roll_angle,
            self.last_dtt,
        ) as i16;

        // self.print_accum_ms += self.last_dtt;
        // if self.print_accum_ms >= 300.0 {
        //     send_bytes_serialized(
        //         format!(
        //             "ypr raw P: {} r {} y {} \n",
        //             pitch_angle, roll_angle, yaw_angle
        //         )
        //         .as_bytes(),
        //     );
        //     // Reset the accumulator after printing.
        //     self.print_accum_ms = 0.0;
        // }


        self.print_accum_ms += self.last_dtt;
        if self.print_accum_ms >= 100.0 {
            //  send_bytes_serialized(
            //      format!(
            //          "Yaw correction: {}\tPitch correction: {}\tRoll correction: {}\n",
            //          yaw_correction, pitch_correction, roll_correction
            //      )
            //      .as_bytes(),
            // //  );
            // let dmp_current_yaw_rate = self.get_yaw_rate(ypr) * 10000.0;

            //             send_bytes_serialized(
            //      format!(
            //          "current raw {}\t dmp: {}\n",
            //          current_yaw_rate, dmp_current_yaw_rate)
            //      .as_bytes(),
            //  );


//             send_bytes_serialized(
//                 format!("Yaw filtered: {} ", current_yaw_rate).as_bytes(),
//             );
//             send_bytes_serialized(format!("Pitch filtered: {} ", pitch_angle,).as_bytes());
//             send_bytes_serialized(format!("Roll filtered: {} ", roll_angle,).as_bytes());

//             send_bytes_serialized(format!("Yaw correction: {}\t  ", yaw_correction, ).as_bytes());
//             send_bytes_serialized(format!("Pitch correction: {}\t ", pitch_correction,).as_bytes());
//             send_bytes_serialized(format!("Roll correction: {}\t ", roll_correction,).as_bytes());
// // 
            // Reset the accumulator after printing.
            self.print_accum_ms = 0.0;
        }

        // Pitch and Roll correction values are applied only when the joystick pitch and roll is 0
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

        // send_bytes(format!(
        //     "Raw Acc: Yaw Acc: {} Pitch Acc: {} Roll Acc: {} | Yaw Gyro: {} Pitch Gyro: {} Roll Gyro: {}\n",
        //     yaw_acc, pitch_acc, roll_acc, yaw_g, pitch_g, roll_g
        // ).as_bytes());

        // send_bytes_serialized(
        //     format!(
        //         "Yaw correction: {} \tPitch correction: {} \tRoll correction: {}\n",
        //         yaw_correction, pitch_correction, roll_correction
        //     )
        //     .as_bytes(),
        // );

            // send_bytes_serialized(format!("Yaw correction: {}\t  ", yaw_correction, ).as_bytes());
            // send_bytes_serialized(format!("Pitch correction: {}\t ", pitch_correction,).as_bytes());
            // send_bytes_serialized(format!("Roll correction: {}\t ", roll_correction,).as_bytes());

        set_motors(motors)
    }

    pub fn get_yaw_angle_rate(&mut self, yaw: I64F34) -> I64F34 {
        let yaw_rate = (yaw - I64F34::from_num(self.last_yaw)) / I64F34::from_num(self.last_dtt);
        self.last_yaw = I64F34::to_num(yaw);
        I64F34::from_num(yaw_rate)
    }

    pub fn get_ypr_angles(
        &mut self,
        accel_x: f32,
        accel_y: f32,
        accel_z: f32,
        gyro_z: f32,
        dt: f32,
    ) -> (I64F34, I64F34, I64F34) {
        let yaw_angle = gyro_z * dt; // *5.0

        let pitch_angle = micromath::F32Ext::atan2(
            accel_x,
            micromath::F32Ext::sqrt(accel_y * accel_y + accel_z * accel_z),
        );
        let roll_angle = micromath::F32Ext::atan2(accel_y, accel_z);
        // (pitch, roll)
        // let yaw_angle  =prev_yaw + (gyro_z * dt);

        // (I32F6::from_num(yaw_angle), I32F6::from_num(pitch_angle), I32F6::from_num(roll_angle))
        (I64F34::from_num(yaw_angle), I64F34::from_num(pitch_angle), I64F34::from_num(roll_angle))
    }
}

fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    const OFFSET: u16 = 0;
    let mut motors = [0; 4];

    let lift = adjust_throttle(lift);
    let ypr_max = get_ypr_max(lift);

    let m0_correction = adjust_input(pitch - yaw, ypr_max);
    let m1_correction = adjust_input(-roll + yaw, ypr_max);
    let m2_correction = adjust_input(-pitch - yaw, ypr_max);
    let m3_correction = adjust_input(roll + yaw, ypr_max);

    if lift >= 180 {
        motors[0] = (lift + m0_correction).max(0) as u16;
        motors[1] = (lift + m1_correction).max(0) as u16;
        motors[2] = (lift + m2_correction).max(0) as u16;
        motors[3] = (lift + m3_correction).max(0) as u16;
    }
    // send_bytes_serialized(format!(" Compute motor values - 0: {}, 1: {}, 2: {}, 3: {} \n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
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
    [0u8; 64]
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

impl<'a> Write for FmtBuffer<'_> {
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

// Define a deadband threshold
const CORRECTION_DEADBAND: i16 = 5;

fn apply_deadband(value: i16) -> i16 {
    if value.abs() < CORRECTION_DEADBAND {
        0
    } else {
        value
    }
}
