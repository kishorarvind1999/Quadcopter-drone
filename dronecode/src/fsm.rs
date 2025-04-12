extern crate alloc;

use crate::butterworth_filter::ButterWorthFilter;
use crate::comms::{send_bytes_serialized, Message};
use crate::constant::*;
use crate::kalman_filter::KalmanFilter;
use crate::pid::{Pid, I64F34};
use crate::yaw_pitch_roll::{angle_calc, YawPitchRoll, YawPitchRollLift, DEG_TO_RAD, GYRO_SCALE};
use alloc::format;
use alloc::string::ToString;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::flash;
use tudelft_quadrupel::led::Led::{Green, Red};
use tudelft_quadrupel::motor::{get_motors, set_motors};
use tudelft_quadrupel::mpu::read_raw;
use tudelft_quadrupel::time::assembly_delay;

static mut FLASH_INDEX: u32 = 0x000000; // Start address
static mut FLASH_READ_INDEX: u32 = 0x000000; // Start read address

/// All implemented states for the FSM.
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
    // Initialize joystick with default commands.
    pub fn new() -> Joystick {
        Joystick {
            command_1: LIFT_UP,
            command_2: ROLL_RIGHT,
        }
    }

    // Update joystick values based on message command.
    pub fn set_joystick_value(&mut self, message: &Message) {
        if message.command <= 1 {
            self.command_1 = message.command
        } else if message.command > 1 && message.command < 10 && message.command != 8 {
            self.command_2 = message.command
        }
    }

    // Return true if joystick is not in neutral position.
    pub fn check_joystick(&self) -> bool {
        if self.command_1 == LIFT_NEUTRAL && self.command_2 == NEUTRAL {
            false
        } else {
            true
        }
    }
}

// Drone operational mode and associated data.
pub struct DroneMode {
    pub current_mode: States,
    pub last_message: Message,
    pub ypr_setpoint: YawPitchRoll,
    pub calibration_check: bool,
    pub pressure_setpoint: u32,
    pub joystick_yprl: YawPitchRollLift,
    pub keyboard_trim_yprl: YawPitchRollLift,
    pub ack: i16,
    pub last_yaw: I64F34,
    pub bat: u16,
    pub last_dtt: I64F34,
    pub print_accum_ms: I64F34,
    pub yaw_kf: KalmanFilter,
    pub pitch_kf: KalmanFilter,
    pub roll_kf: KalmanFilter,
    pub previous_mode: Option<States>,
    pub estimated_height: I64F34,
    pub height_setpoint: I64F34,
    pub accel_bias: I64F34,
    pub pressure_bw: ButterWorthFilter,
    pub target_height: I64F34,
    pub acc_bias_z: I64F34,
    pub prev_joystick_lift: i16,
    pub height_initialized: bool,
}

impl DroneMode {
    // Create a new DroneMode with default values.
    pub fn new() -> Self {
        DroneMode {
            current_mode: States::Safe,
            last_message: Message::new(),
            calibration_check: false,
            ypr_setpoint: YawPitchRoll {
                yaw: I64F34::from_num(0),
                pitch: I64F34::from_num(0),
                roll: I64F34::from_num(0),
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
            yaw_kf: KalmanFilter::new(),
            pitch_kf: KalmanFilter::new(),
            roll_kf: KalmanFilter::new(),
            last_yaw: I64F34::from_num(0),
            bat: 0,
            last_dtt: I64F34::from_num(10),
            print_accum_ms: I64F34::from_num(0),
            previous_mode: None,
            estimated_height: I64F34::from_num(0.0),
            height_setpoint: I64F34::from_num(0.0),
            accel_bias: I64F34::from_num(0.0),
            pressure_bw: ButterWorthFilter::new(I64F34::from_num(0.5)),
            target_height: I64F34::from_num(0.0),
            acc_bias_z: I64F34::from_num(0),
            prev_joystick_lift: 0,
            height_initialized: false,
        }
    }

    /// Process input and change state if required.
    pub fn process_input(
        &mut self,
        message: &Message,
        joystick: &Joystick,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
    ) {
        // Closure to switch modes only when the joystick is neutral and calibration is complete.
        let try_switch_mode = |target_state: States, mode_msg: &str| -> States {
            if joystick.check_joystick() {
                send_bytes_serialized(
                    "Cannot switch as joystick is not in neutral \n"
                        .to_string()
                        .as_bytes(),
                );
                return States::Safe;
            }

            if !self.calibration_check {
                send_bytes_serialized(
                    "Cannot switch mode as calibration has not been completed.\n"
                        .to_string()
                        .as_bytes(),
                );
                return States::Safe;
            }

            send_bytes_serialized(mode_msg.to_string().as_bytes());
            target_state
        };
        self.current_mode = match self.current_mode {
            // Manual Mode Transistions
            States::Manual => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
                _ => States::Manual,
            },
            // Safe mode transistions
            States::Safe => match message.command {
                MANUAL_MODE => {
                    if joystick.check_joystick() {
                        send_bytes_serialized(
                            "Cannot switch as joystick is not in neutral \n"
                                .to_string()
                                .as_bytes(),
                        );
                        States::Safe
                    } else {
                        send_bytes_serialized("Switching to manual:\n".to_string().as_bytes());
                        States::Manual
                    }
                }
                KB_PANIC_MODE | EXIT => States::Panic,
                CALIBRATION_MODE => States::Calibration,
                READ_LOGS => States::ReadLogs,
                YAW_CONTROLLED_MODE => {
                    try_switch_mode(States::YawControl, "Switching to YawControl:\n")
                }
                FULL_CONTROL_MODE => {
                    try_switch_mode(States::FullControl, "Switching to FullControl:\n")
                }
                RAW_SENSING_MODE => {
                    try_switch_mode(States::RawSensing, "Switching to  RawSensing:\n")
                }
                _ => States::Safe,
            },
            // Calibration Mode Transistions
            States::Calibration => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
                _ => States::Calibration,
            },
            // YawControl Mode Transistions and PID Tuning
            States::YawControl => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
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
            // FullControl Mode Transistions and PID Tuning
            States::FullControl => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
                HEIGHT_CONTROL_MODE => {
                    self.height_setpoint = I64F34::from_num(read_pressure());
                    self.previous_mode = Some(States::FullControl);
                    self.prev_joystick_lift = self.joystick_yprl.lift;
                    self.height_initialized = false;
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
                    pid_pitch.kd += I64F34::from_num(10);
                    pid_roll.kd += I64F34::from_num(10);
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
            // HeightControl Mode Transistions and PID Tuning
            States::HeightControl => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
                FULL_CONTROL_MODE => States::FullControl,
                RAW_SENSING_MODE => States::RawSensing,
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
            // RawSensing Mode Transistions and PID Tuning
            States::RawSensing => match message.command {
                EXIT | KB_PANIC_MODE | KB_SAFE_MODE => States::Panic,
                HEIGHT_CONTROL_MODE => {
                    self.height_setpoint = I64F34::from_num(read_pressure());
                    self.previous_mode = Some(States::RawSensing);
                    self.prev_joystick_lift = self.joystick_yprl.lift;
                    self.height_initialized = false;
                    States::HeightControl
                }
                KP_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_P_UP => {
                    pid_pitch.kp += I64F34::from_num(1);
                    pid_roll.kp += I64F34::from_num(1);
                    States::RawSensing
                }
                KP_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN => {
                    if pid_pitch.kp > 0 {
                        pid_pitch.kp -= I64F34::from_num(1);
                    }
                    if pid_roll.kp > 0 {
                        pid_roll.kp -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                KD_CONST_PLUS | KB_TRIM_ROLL_PITCH_CONTROL_D_UP => {
                    pid_pitch.kd += I64F34::from_num(10);
                    pid_roll.kd += I64F34::from_num(10);
                    States::RawSensing
                }
                KD_CONST_MINUS | KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN => {
                    if pid_pitch.kd > 0 {
                        pid_pitch.kd -= I64F34::from_num(1);
                    }
                    if pid_roll.kd > 0 {
                        pid_roll.kd -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                KI_CONST_PLUS => {
                    pid_pitch.ki += I64F34::from_num(1);
                    pid_roll.ki += I64F34::from_num(1);
                    States::RawSensing
                }
                KI_CONST_MINUS => {
                    if pid_pitch.ki > 0 {
                        pid_pitch.ki -= I64F34::from_num(1);
                    }
                    if pid_roll.ki > 0 {
                        pid_roll.ki -= I64F34::from_num(1);
                    }
                    States::RawSensing
                }
                _ => States::RawSensing,
            },
            // ReadLogs Mode Transisitions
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

        self.process_state(message, ypr, pid_yaw, pid_pitch, pid_roll, pid_height);
    }

    /// Process current state and call the corresponding handler function.
    pub fn process_state(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
    ) {
        match self.current_mode {
            States::Safe => self.handle_safe_mode(),
            States::Panic => self.handle_panic_mode(message),
            States::Manual => {
                // Only handle if message has changed.
                if self.last_message != *message {
                    let motors = self.handle_manual_mode(message);
                    set_motors(motors);
                    self.last_message = message.clone();
                }
            }
            States::Calibration => self.handle_calibration_mode(message, ypr),
            States::YawControl => self.handle_yaw_control_mode(message, ypr, pid_yaw),
            States::FullControl => {
                self.handle_full_control_mode(message, ypr, pid_yaw, pid_pitch, pid_roll)
            }
            States::RawSensing => {
                self.handle_raw_sensing_mode(message, ypr, pid_yaw, pid_pitch, pid_roll)
            }
            States::ReadLogs => self.handle_log_mode(),
            States::HeightControl => self.handle_height_control_mode(
                message, &ypr, pid_yaw, pid_pitch, pid_roll, pid_height,
            ),
            // _ => {}
        }
    }

    // Handle manual mode, process joystick/keyboard input, and return computed motor values.
    pub fn handle_manual_mode(&mut self, message: &Message) -> [u16; 4] {
        match message.command {
            // Process joystick lift commands.
            LIFT_UP => {
                let lift = message.value;
                self.joystick_yprl.lift = if lift.abs() < 25 { 0 } else { lift };
            }
            // Reset YPR when neutral command is received.
            LIFT_NEUTRAL => {
                self.joystick_yprl.lift = 0;
            }
            NEUTRAL => {
                self.joystick_yprl.yaw = 0;
                self.joystick_yprl.pitch = 0;
                self.joystick_yprl.roll = 0;
            }
            // Process pitch commands.
            PITCH_UP | PITCH_DOWN => {
                let pitch = message.value;
                self.joystick_yprl.pitch = if pitch.abs() < 25 {
                    0
                } else if pitch > 0 {
                    ((pitch + 25) * 2) / 9
                } else {
                    ((pitch - 25) * 2) / 9
                };
            }
            // Process roll commands.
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
            // Process yaw commands.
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

            // Adjust trims for keyboard commands.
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

        // Combine joystick and keyboard inputs.
        let combined_yprl = YawPitchRollLift {
            yaw: self.joystick_yprl.yaw + self.keyboard_trim_yprl.yaw,
            pitch: self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
            roll: self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
            lift: if self.joystick_yprl.lift > 180 {
                (self.joystick_yprl.lift + self.keyboard_trim_yprl.lift).clamp(0, 400)
            } else {
                0
            },
        };

        // Compute and return motor values based on combined inputs.
        compute_motor_values(
            combined_yprl.yaw,
            combined_yprl.pitch,
            combined_yprl.roll,
            combined_yprl.lift,
        )
    }

    /// Handles the drone's behavior in Safe Mode.
    pub fn handle_safe_mode(&mut self) {
        if self.current_mode == States::Safe {
            Green.toggle();
            set_motors([0, 0, 0, 0]);

            // Reset all control inputs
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

    /// Handles reading and processing logged data from flash memory
    pub fn handle_log_mode(&mut self) {
        if self.current_mode == States::ReadLogs {
            let mut combined_buffer: [u8; 12] = [0u8; 12]; // Buffer for 6 i16 values (12 bytes)

            loop {
                unsafe {
                    // Read two 8-byte chunks from flash
                    let mut chunk1: [u8; 8] = [0u8; 8];
                    let _read_val = flash::flash_read_bytes(FLASH_READ_INDEX, &mut chunk1);
                    FLASH_READ_INDEX += 8;

                    let mut chunk2: [u8; 8] = [0u8; 8];
                    let _read_val = flash::flash_read_bytes(FLASH_READ_INDEX, &mut chunk2);
                    FLASH_READ_INDEX += 8;

                    // Combine chunks into 12-byte buffer
                    combined_buffer[..8].copy_from_slice(&chunk1);
                    combined_buffer[8..12].copy_from_slice(&chunk2[..4]);

                    // Decode i16 values from bytes
                    let mut decoded_vals: [i16; 6] = [0; 6];
                    for i in 0..6 {
                        let start = i * 2;
                        let pair = [combined_buffer[start], combined_buffer[start + 1]];
                        decoded_vals[i] = i16::from_ne_bytes(pair);
                    }

                    // Send decoded values via serial
                    send_bytes_serialized(format!("flash data {:?}\n", decoded_vals).as_bytes());

                    // Stop if we've read all available data
                    if FLASH_INDEX <= FLASH_READ_INDEX {
                        break;
                    }
                }
            }

            // Reset flash pointers and erase chip
            unsafe {
                FLASH_INDEX = 0x000000; // Start address
                FLASH_READ_INDEX = 0x000000; // Start read address
            }

            let _ = flash::flash_chip_erase();

            // Return to safe mode
            self.current_mode = States::Safe;
            self.handle_safe_mode();
        }
    }

    /// Handles emergency panic mode
    pub fn handle_panic_mode(&mut self, message: &Message) {
        if self.last_message != *message || self.ack > 55 || self.bat < 1100 {
            send_bytes_serialized(format!("State: Panic\n").to_string().as_bytes());

            Red.on(); // Visual panic indicator

            // Find minimum motor speed to equalize all motors
            let motors = get_motors();
            let mut min = motors[0];
            for i in 1..4 {
                if motors[i] < min {
                    min = motors[i];
                }
            }

            // Equalize and ramp down motors over ~1 second
            set_motors([min, min, min, min]);
            for i in (0..min).rev() {
                Red.toggle(); // Blink during shutdown
                set_motors([i, i, i, i]);
                assembly_delay(10_000); //~10ms delay

                // Send motor status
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

            // Return to safe mode
            self.current_mode = States::Safe;
            self.handle_safe_mode();
        }
    }

    /// Handles sensor calibration mode
    pub fn handle_calibration_mode(&mut self, message: &Message, ypr: &YawPitchRoll) {
        if message.command == CALIBRATION_MODE {
            self.calibration_check = true;

            // Get and store sensor readings
            let (accel, _) = read_raw().unwrap();
            self.accel_bias = I64F34::from_num(accel.z) - I64F34::from_num(9.81);
            self.ypr_setpoint = *ypr;
            self.last_yaw = self.ypr_setpoint.yaw;
            let pressure = read_pressure();
            self.pressure_setpoint = pressure;

            // Send confirmation with setpoint values
            send_bytes_serialized(
                format!(
                    "Setpoints saved - YPR: {} {} {}, AccBias: {:.2}, Pressure {} \n",
                    self.ypr_setpoint.yaw,
                    self.ypr_setpoint.pitch,
                    self.ypr_setpoint.roll,
                    self.accel_bias,
                    self.pressure_setpoint
                )
                .as_bytes(),
            );

            self.last_message = message.clone();
        }
    }

    /// Handles yaw control mode using PID controller
    pub fn handle_yaw_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
    ) {
        // Set joystick_yprl and keyboard_trim_yprl values in drone struct
        let _ = self.handle_manual_mode(message);

        // Calculate current and desired yaw rates
        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000;
        let desired_yaw_rate = self.joystick_yprl.yaw / 10; // Scale from [-200,200] to [-20,20]

        // Get PID correction for yaw
        let yaw_correction = pid_yaw.pid_correction(
            I64F34::from_num(desired_yaw_rate),
            current_yaw_rate,
            self.last_dtt,
        ) as i16;

        // Combine lift inputs with clamping
        let combined_lift = if self.joystick_yprl.lift >= 180 {
            (self.joystick_yprl.lift + self.keyboard_trim_yprl.lift).clamp(0, 400)
        } else {
            self.joystick_yprl.lift
        };

        // Compute and set motor values with yaw correction
        let motors = compute_motor_values(
            self.joystick_yprl.yaw + yaw_correction + self.keyboard_trim_yprl.yaw,
            self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
            self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
            combined_lift,
        );

        set_motors(motors)
    }

    /// Handles full control mode with PID for all axes
    pub fn handle_full_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
    ) {
        // Set joystick_yprl and keyboard_trim_yprl values in drone struct
        let _ = self.handle_manual_mode(message);

        // Calculate current and desired yaw rates
        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000;
        let desired_yaw_rate = (self.joystick_yprl.yaw / 10) as f64;

        // Get PID corrections for all axes
        let yaw_correction = pid_yaw.pid_correction(
            I64F34::from_num(desired_yaw_rate),
            current_yaw_rate,
            self.last_dtt,
        ) as i16;
        let pitch_correction =
            pid_pitch.pid_correction(self.ypr_setpoint.pitch, ypr.pitch, self.last_dtt) as i16;
        let roll_correction =
            pid_roll.pid_correction(self.ypr_setpoint.roll, ypr.roll, self.last_dtt) as i16;

        // Combine lift inputs with clamping
        let combined_lift = if self.joystick_yprl.lift >= 180 {
            (self.joystick_yprl.lift + self.keyboard_trim_yprl.lift).clamp(0, 400)
        } else {
            self.joystick_yprl.lift
        };

        // Compute motor values with appropriate corrections
        let motors = if self.joystick_yprl.pitch == 0 && self.joystick_yprl.roll == 0 {
            // Apply PID corrections when no manual pitch/roll input
            compute_motor_values(
                self.keyboard_trim_yprl.yaw + self.joystick_yprl.yaw + yaw_correction,
                self.keyboard_trim_yprl.pitch + pitch_correction,
                self.keyboard_trim_yprl.roll + roll_correction,
                combined_lift,
            )
        } else {
            // Use direct manual control when there's input
            compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction + self.keyboard_trim_yprl.yaw,
                self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
                self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
                combined_lift,
            )
        };

        set_motors(motors);
    }

    /// Calculates the current yaw rate using the last yaw value and time delta
    pub fn get_yaw_rate(&mut self, ypr: &YawPitchRoll) -> I64F34 {
        // use the dt provided from the control loop (last_dtt)
        let dt = self.last_dtt;
        // send_bytes_serialized(format!("Dtt {} - \n", dt).as_bytes());
        (ypr.yaw - self.last_yaw) / dt
    }

    /// Handles height control mode with PID stabilization
    pub fn handle_height_control_mode(
        &mut self,
        message: &Message,
        ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
        pid_height: &mut Pid,
    ) {
        // Exit if lift input changes
        if self.prev_joystick_lift != self.joystick_yprl.lift {
            if let Some(prev_mode) = self.previous_mode.take() {
                self.current_mode = prev_mode;
            }
            return;
        }
        // Calibrate accelerometer bias if not done
        if self.acc_bias_z == I64F34::from_num(0) {
            let mut sum = I64F34::from_num(0);
            for _ in 0..50 {
                let (accel, _) = read_raw().unwrap();
                sum += I64F34::from_num(accel.z);
            }
            self.acc_bias_z = sum / I64F34::from_num(50);
            send_bytes_serialized(b"[INIT] Calibrated acc_bias_z.\n");
        }

        // Set joystick_yprl and keyboard_trim_yprl values in drone struct
        let _ = self.handle_manual_mode(message);

        // Calculate height from barometer sensor
        let raw_pressure = I64F34::from_num(read_pressure());
        let filtered_pressure = self.pressure_bw.apply_fixedpoint(raw_pressure);
        let pa_per_meter = I64F34::from_num(12.0);
        let baro_height =
            (I64F34::from_num(self.pressure_setpoint) - filtered_pressure) / pa_per_meter;
        self.estimated_height = baro_height;

        // Initialize target height if first run
        if !self.height_initialized {
            self.target_height = self.estimated_height;
            self.height_initialized = true;
            send_bytes_serialized(
                format!(
                    "[HEIGHT CTRL INIT] Target height set to {:.2} m\n",
                    self.target_height
                )
                .as_bytes(),
            );
        }

        // Get current attitude angles and rates
        let pitch_angle = ypr.pitch;
        let roll_angle = ypr.roll;
        let current_yaw_rate = self.get_yaw_rate(ypr) * 10000;
        let desired_yaw_rate = I64F34::from_num(self.joystick_yprl.yaw / 10);

        // Calculate PID corrections for all axes
        let yaw_correction = pid_yaw.pid_correction(
            desired_yaw_rate,
            I64F34::from_num(current_yaw_rate),
            self.last_dtt,
        ) as i16;

        let pitch_correction =
            pid_pitch.pid_correction(self.ypr_setpoint.pitch, pitch_angle, self.last_dtt) as i16;
        let roll_correction =
            pid_roll.pid_correction(self.ypr_setpoint.roll, roll_angle, self.last_dtt) as i16;

        let height_correction = pid_height
            .pid_correction(self.target_height, self.estimated_height, self.last_dtt)
            .clamp(-200, 200);

        // Combine lift with height correction
        let combined_lift = if self.joystick_yprl.lift >= 180 {
            (self.joystick_yprl.lift + self.keyboard_trim_yprl.lift + height_correction as i16)
                .clamp(0, 400)
        } else {
            self.joystick_yprl.lift
        };

        // Compute and set motor values
        let motors = compute_motor_values(
            self.keyboard_trim_yprl.yaw + self.joystick_yprl.yaw + yaw_correction,
            self.keyboard_trim_yprl.pitch + pitch_correction,
            self.keyboard_trim_yprl.roll + roll_correction,
            combined_lift,
        );

        set_motors(motors);
    }

    /// Handle RawSensing mode: Process raw sensor data, apply filtering, and compute PID corrections.
    pub fn handle_raw_sensing_mode(
        &mut self,
        message: &Message,
        _ypr: &YawPitchRoll,
        pid_yaw: &mut Pid,
        pid_pitch: &mut Pid,
        pid_roll: &mut Pid,
    ) {
        // Set joystick_yprl and keyboard_trim_yprl values in drone struct
        let _ = self.handle_manual_mode(message);

        // Read raw accelerometer and gyroscope data
        let (accel, gyro) = read_raw().unwrap();

        // Extract individual sensor readings
        let yaw_acc = accel.z;
        let pitch_acc = accel.x;
        let roll_acc = accel.y;

        let yaw_g = gyro.z;
        let pitch_g = gyro.x;
        let roll_g = gyro.y;

        // Prepare data for flash storage
        let buffer: [i16; 6] = [yaw_acc, pitch_acc, roll_acc, yaw_g, pitch_g, roll_g];
        const FLASH_SIZE: u32 = 128 * 1024; // 128 KB flash
        let mut byte_buffer = [0u8; 12]; // 6 i16 * 2 bytes

        // Convert i16 values to bytes for flash storage
        for (i, &val) in buffer.iter().enumerate() {
            let bytes = val.to_ne_bytes();
            let start = i * 2;
            if start + 2 > byte_buffer.len() {
                send_bytes_serialized(b"Index out of bounds\n");
            }
            byte_buffer[start..start + 2].copy_from_slice(&bytes);
        }

        // Write data to flash in 8-byte chunks
        for chunk in byte_buffer.chunks(8) {
            unsafe {
                if FLASH_INDEX + 8 > FLASH_SIZE {
                    break; // Stop if flash is full
                }
                let mut padded_chunk = [0u8; 8];
                padded_chunk[..chunk.len()].copy_from_slice(chunk);

                if let Err(e) = flash::flash_write_bytes(FLASH_INDEX, &padded_chunk) {
                    send_bytes_serialized(b"Flash write error\n");
                    break;
                }
                FLASH_INDEX += 8;
            }
        }

        // Convert gyro readings to radians per second using fixed-point
        let gyro_z = I64F34::from_num(gyro.z);
        let gyro_x = I64F34::from_num(gyro.x);
        let gyro_y = I64F34::from_num(gyro.y);

        let yaw_rate_rads = (gyro_z / GYRO_SCALE) * DEG_TO_RAD;
        let pitch_rate_rads = (gyro_x / GYRO_SCALE) * DEG_TO_RAD;
        let roll_rate_rads = (gyro_y / GYRO_SCALE) * DEG_TO_RAD;

        // Calculate angles from raw sensor data
        let (mut yaw_angle, mut pitch_angle, mut roll_angle) = self.get_ypr_angles_fixedpoint(
            I64F34::from_num(pitch_acc),
            I64F34::from_num(roll_acc),
            I64F34::from_num(yaw_acc),
            yaw_rate_rads,
            self.last_dtt,
        );

        // Apply Kalman filtering to angles
        yaw_angle = self.yaw_kf.update(yaw_angle, yaw_rate_rads, self.last_dtt);

        pitch_angle = self
            .pitch_kf
            .update(pitch_angle, pitch_rate_rads, self.last_dtt);
        roll_angle = self
            .roll_kf
            .update(roll_angle, roll_rate_rads, self.last_dtt);

        // Calculate desired yaw rate from joystick input
        let desired_yaw_rate = I64F34::from_num(self.joystick_yprl.yaw / 10); // Scale from [-200,200] to [-20,20]

        let current_yaw_rate = self.get_yaw_angle_rate(yaw_angle) * I64F34::from_num(-10.0);

        // Compute PID corrections for all axes
        let yaw_correction =
            pid_yaw.pid_correction(desired_yaw_rate, current_yaw_rate, self.last_dtt) as i16;
        let pitch_correction = pid_pitch.pid_correction(
            I64F34::from_num(self.ypr_setpoint.pitch),
            pitch_angle,
            self.last_dtt,
        ) as i16;
        let roll_correction = pid_roll.pid_correction(
            I64F34::from_num(self.ypr_setpoint.roll),
            roll_angle,
            self.last_dtt,
        ) as i16;

        // Combine lift inputs with clamping
        let combined_lift = if self.joystick_yprl.lift >= 180 {
            (self.joystick_yprl.lift + self.keyboard_trim_yprl.lift).clamp(0, 400)
        } else {
            self.joystick_yprl.lift
        };

        // Compute motor values with appropriate corrections
        let motors = if self.joystick_yprl.pitch == 0 && self.joystick_yprl.roll == 0 {
            // Apply PID corrections when no manual input
            compute_motor_values(
                self.keyboard_trim_yprl.yaw + self.joystick_yprl.yaw + yaw_correction,
                self.keyboard_trim_yprl.pitch + pitch_correction,
                self.keyboard_trim_yprl.roll + roll_correction,
                combined_lift,
            )
        } else {
            // Use direct manual control when there's input
            compute_motor_values(
                self.joystick_yprl.yaw + yaw_correction + self.keyboard_trim_yprl.yaw,
                self.joystick_yprl.pitch + self.keyboard_trim_yprl.pitch,
                self.joystick_yprl.roll + self.keyboard_trim_yprl.roll,
                combined_lift,
            )
        };

        set_motors(motors)
    }

    /// Calculates the yaw angle rate from current and previous yaw angles
    pub fn get_yaw_angle_rate(&mut self, yaw: I64F34) -> I64F34 {
        let yaw_rate = (yaw - I64F34::from_num(self.last_yaw)) / I64F34::from_num(self.last_dtt);
        self.last_yaw = I64F34::to_num(yaw);
        I64F34::from_num(yaw_rate)
    }

    /// Calculates yaw, pitch, and roll angles from raw accelerometer data using fixed-point arithmetic
    pub fn get_ypr_angles_fixedpoint(
        &mut self,
        accel_x: I64F34,
        accel_y: I64F34,
        accel_z: I64F34,
        gyro_z: I64F34,
        dt: I64F34,
    ) -> (I64F34, I64F34, I64F34) {
        let yaw_angle = gyro_z * dt; // *5.0

        let pitch_angle = angle_calc(accel_x, accel_y, accel_z);

        let roll_angle = angle_calc(accel_y, accel_z, I64F34::from_num(0));

        (yaw_angle, pitch_angle, roll_angle)
    }
}

/// Computes motor values from control inputs
fn compute_motor_values(yaw: i16, pitch: i16, roll: i16, lift: i16) -> [u16; 4] {
    let mut motors = [0; 4];

    let lift = adjust_throttle(lift);
    let ypr_max = get_ypr_max(lift);

    // Calculate motor corrections
    let m0_correction = adjust_input(pitch - yaw, ypr_max);
    let m1_correction = adjust_input(-roll + yaw, ypr_max);
    let m2_correction = adjust_input(-pitch - yaw, ypr_max);
    let m3_correction = adjust_input(roll + yaw, ypr_max);

    // Apply corrections if throttle is above minimum
    if lift >= 180 {
        motors[0] = (lift + m0_correction).max(0) as u16;
        motors[1] = (lift + m1_correction).max(0) as u16;
        motors[2] = (lift + m2_correction).max(0) as u16;
        motors[3] = (lift + m3_correction).max(0) as u16;
    }

    motors
}

/// Adjusts input value to stay within specified maximum range
fn adjust_input(value: i16, max: i16) -> i16 {
    let max = max.abs();
    value.clamp(-max, max)
}

/// Adjusts throttle input to appropriate range
fn adjust_throttle(value: i16) -> i16 {
    (value.clamp(0, 600) * 3) / 2
}

/// Calculates maximum allowed yaw/pitch/roll value based on current lift
fn get_ypr_max(lift: i16) -> i16 {
    if lift > 390 {
        600 - lift
    } else {
        lift - 180
    }
}
