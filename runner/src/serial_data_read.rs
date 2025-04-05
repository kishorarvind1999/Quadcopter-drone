use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::comms;
use crate::SerialData;
use crate::SerialPort;

/// The DroneMessage enum with different message types that can be parsed from serial data.
#[derive(Debug)]
enum DroneMessage {
    Dtt(String),
    Mtr([i32; 4]),
    Ypr([f32; 3]),
    KeyboardYprl([f32; 4]),
    Acc([i32; 3]),
    Bat(i32),
    Bar(i32),
    State(String),
    YawError(f32),
    PitchError(f32),
    RollError(f32),
    AckNeutral,
    AckJoystickDisconnect,
    AckExit,
    AckLiftNeutral,
    Acknowledgement,
    YawPid { kp: f32, ki: f32, kd: f32 },
    PitchRollPid { kp: f32, ki: f32, kd: f32 },
    JoystickNotNeutral,
    Unknown(String),
}

// Implement methods for parsing and updating serial data.
impl DroneMessage {
    /// Parse a line from the serial data into the corresponding DroneMessage variant.
    fn parse(line: &str) -> Self {
        // Match different line types and parse accordingly.
        if line.starts_with("DTT:") {
            DroneMessage::Dtt(line[4..].trim().to_string())
        } else if line.starts_with("MTR:") {
            let values: Vec<i32> = line[4..]
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if values.len() == 4 {
                DroneMessage::Mtr([values[0], values[1], values[2], values[3]])
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("YPR") {
            let values: Vec<f32> = line[3..]
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if values.len() == 3 {
                DroneMessage::Ypr([values[0], values[1], values[2]])
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.contains("Cannot switch as joystick is not in neutral") {
            DroneMessage::JoystickNotNeutral
        } else if line.starts_with("Keyboard yprl values:") {
            let content = line["Keyboard yprl values:".len()..].trim();
            let mut yprl = [0.0; 4];
            for part in content.split(',') {
                let part = part.trim();
                if let Some(val) = part.strip_prefix("Y ").and_then(|s| s.parse().ok()) {
                    yprl[0] = val;
                } else if let Some(val) = part.strip_prefix("P ").and_then(|s| s.parse().ok()) {
                    yprl[1] = val;
                } else if let Some(val) = part.strip_prefix("R ").and_then(|s| s.parse().ok()) {
                    yprl[2] = val;
                } else if let Some(val) = part.strip_prefix("L ").and_then(|s| s.parse().ok()) {
                    yprl[3] = val;
                }
            }
            DroneMessage::KeyboardYprl(yprl)
        } else if line.starts_with("ACC") {
            let values: Vec<i32> = line[3..]
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if values.len() == 3 {
                DroneMessage::Acc([values[0], values[1], values[2]])
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("BAT") {
            if let Ok(val) = line[3..].trim().parse() {
                DroneMessage::Bat(val)
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("BAR") {
            if let Ok(val) = line[3..].trim().parse() {
                DroneMessage::Bar(val)
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("State:") {
            DroneMessage::State(line[6..].trim().to_string())
        } else if line.starts_with("Yaw error:") {
            if let Ok(val) = line[10..].trim().parse() {
                DroneMessage::YawError(val)
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("Pitch error:") {
            if let Ok(val) = line[12..].trim().parse() {
                DroneMessage::PitchError(val)
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("Roll error:") {
            if let Ok(val) = line[11..].trim().parse() {
                DroneMessage::RollError(val)
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("ACK_N") {
            DroneMessage::AckNeutral
        } else if line.starts_with("ACK_JY") {
            DroneMessage::AckJoystickDisconnect
        } else if line.starts_with("ACK_E") {
            DroneMessage::AckExit
        } else if line.starts_with("ACK_LF") {
            DroneMessage::AckLiftNeutral
        } else if line.starts_with("ACK_C") {
            DroneMessage::Acknowledgement
        } else if line.starts_with("YAW_PID") {
            let mut kp = None;
            let mut ki = None;
            let mut kd = None;

            for token in line.split_whitespace() {
                if let Some(val) = token.strip_prefix("kp=").and_then(|s| s.parse().ok()) {
                    kp = Some(val);
                } else if let Some(val) = token.strip_prefix("ki=").and_then(|s| s.parse().ok()) {
                    ki = Some(val);
                } else if let Some(val) = token.strip_prefix("kd=").and_then(|s| s.parse().ok()) {
                    kd = Some(val);
                }
            }

            if let (Some(kp), Some(ki), Some(kd)) = (kp, ki, kd) {
                DroneMessage::YawPid { kp, ki, kd }
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else if line.starts_with("PITCH_ROLL_PID") {
            let mut kp = None;
            let mut ki = None;
            let mut kd = None;

            for token in line.split_whitespace() {
                if let Some(val) = token.strip_prefix("kp=").and_then(|s| s.parse().ok()) {
                    kp = Some(val);
                } else if let Some(val) = token.strip_prefix("ki=").and_then(|s| s.parse().ok()) {
                    ki = Some(val);
                } else if let Some(val) = token.strip_prefix("kd=").and_then(|s| s.parse().ok()) {
                    kd = Some(val);
                }
            }

            if let (Some(kp), Some(ki), Some(kd)) = (kp, ki, kd) {
                DroneMessage::PitchRollPid { kp, ki, kd }
            } else {
                DroneMessage::Unknown(line.to_string())
            }
        } else {
            DroneMessage::Unknown(line.to_string())
        }
    }

    /// Update the serial data structure based on the parsed DroneMessage.
    fn update_serial_data(&self, serial_data: &mut SerialData) {
        match self {
            DroneMessage::Dtt(value) => serial_data.dtt = Some(value.clone()),
            DroneMessage::Mtr(values) => serial_data.mtr = Some(*values),
            DroneMessage::Ypr(values) => serial_data.ypr = Some(*values),
            DroneMessage::KeyboardYprl(values) => serial_data.keyboard_yprl = Some(*values),
            DroneMessage::Acc(values) => serial_data.acc = Some(*values),
            DroneMessage::Bat(value) => serial_data.bat = Some(*value),
            DroneMessage::Bar(value) => serial_data.bar = Some(*value),
            DroneMessage::State(value) => serial_data.state = Some(value.clone()),
            DroneMessage::YawError(value) => serial_data.yaw_error = Some(*value),
            DroneMessage::PitchError(value) => serial_data.pitch_error = Some(*value),
            DroneMessage::RollError(value) => serial_data.roll_error = Some(*value),
            DroneMessage::AckNeutral => serial_data.ack_neutral = true,
            DroneMessage::AckExit => serial_data.ack_exit_joystick = true,
            DroneMessage::AckLiftNeutral => serial_data.ack_lift_neutral = true,
            DroneMessage::Acknowledgement => serial_data.acknowledgement = true,
            DroneMessage::AckJoystickDisconnect => {
                serial_data.ack_joystick_disconnect = true;
            }
            DroneMessage::JoystickNotNeutral => {
                serial_data.joystick_not_neutral_message = true;
                serial_data.joystick_not_neutral_timer = Some(std::time::Instant::now());
            }
            DroneMessage::YawPid { kp, ki, kd } => {
                serial_data.pid_yaw_kp = Some(*kp);
                serial_data.pid_yaw_ki = Some(*ki);
                serial_data.pid_yaw_kd = Some(*kd);
            }
            DroneMessage::PitchRollPid { kp, ki, kd } => {
                serial_data.pid_pitch_roll_kp = Some(*kp);
                serial_data.pid_pitch_roll_ki = Some(*ki);
                serial_data.pid_pitch_roll_kd = Some(*kd);
            }
            DroneMessage::Unknown(line) => {
                // Do not handle unkown message types
            }
        }
    }
}

/// Function to read serial data from the given port and process the messages.
pub fn read_serial_data(port: PathBuf, serial_data: Arc<Mutex<SerialData>>) {
    // Open the serial port with a timeout of 1 second.
    let mut serial = SerialPort::open(port, 115200).unwrap();
    serial.set_read_timeout(Duration::from_secs(1)).unwrap();

    let mut buf = [0u8; 255]; // Buffer to hold incoming data
    let mut message_buffer = Vec::new(); // Buffer to accumulate message data.

    loop {
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                message_buffer.extend_from_slice(&buf[..num]);

                // Deserialize the incoming data into a string message.
                if let Some(data) = comms::deserialize_message(&mut message_buffer) {
                    // If message does not contain "ACKNOW", print the message.
                    if !data.contains("ACK_C") {
                        println!("{}", data);
                    }

                    // Lock the serial data to update it.
                    let mut serial_data = serial_data.lock().unwrap();

                    // Process each line of the data and update serial data.
                    for line in data.lines() {
                        let message = DroneMessage::parse(line);
                        message.update_serial_data(&mut serial_data);
                    }
                }
            }
            
            Err(e) => eprintln!("Serial read error: {:?}", e),
            _ => {} // Skip empty or unknown responses
        }
    }
}
