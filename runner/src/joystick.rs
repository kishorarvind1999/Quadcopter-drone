use serde::{Deserialize, Serialize};
use std::env::args;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use gilrs::{Gilrs, Event as GilrsEvent, Axis, Button, EventType};
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};
use tudelft_serial_upload::serial2::SerialPort;
use std::io::Write;
use std::collections::HashMap;
use postcard::to_stdvec;

// --- Command and state definitions ---

const LIFT_UP: i16 = 0;
const LIFT_DOWN: i16 = 1;
const ROLL_RIGHT: i16 = 2;
const ROLL_LEFT: i16 = 3;
const PITCH_DOWN: i16 = 4;
const PITCH_UP: i16 = 5;
const YAW_RIGHT: i16 = 6;
const YAW_LEFT: i16 = 7;
const EXIT: i16 = 8;
const NEUTRAL: i16 = 9; // Neutral state when no command is active

#[derive(Serialize, Deserialize, Debug, PartialEq)]
pub struct Message {
    pub command: i16,
    pub value: i16,
}


#[derive(Debug, Default)]
pub struct JoystickState {
    pub buttons: HashMap<Button, f32>,
    pub axes: HashMap<Axis, f32>,
    pub current_command: Option<i16>,
    // Remove or replace last_command...
    pub last_message: Option<Message>,
}

impl JoystickState {
    /// Maps joystick inputs to numeric drone commands and updates the current command.
    fn map_to_command(&mut self) {
        let is_initial_position = self.axes.values().all(|&v| v.abs() < 0.1)
            && self.buttons.values().all(|&v| v == 0.0);

        if is_initial_position {
            self.current_command = Some(NEUTRAL);
            return;
        }

        // Throttle: LeftStickY (up/down)
        if let Some(throttle) = self.axes.get(&Axis::LeftStickY) {
            if *throttle > 0.5 {
                self.current_command = Some(LIFT_UP);
                return;
            } else if *throttle < -0.5 {
                self.current_command = Some(LIFT_DOWN);
                return;
            }
        }

        // Roll: LeftStickX (left/right)
        if let Some(roll) = self.axes.get(&Axis::LeftStickX) {
            if *roll > 0.5 {
                self.current_command = Some(ROLL_RIGHT);
                return;
            } else if *roll < -0.5 {
                self.current_command = Some(ROLL_LEFT);
                return;
            }
        }

        // Pitch: RightStickY (forward/backward)
        if let Some(pitch) = self.axes.get(&Axis::RightStickY) {
            if *pitch > 0.5 {
                self.current_command = Some(PITCH_DOWN);
                return;
            } else if *pitch < -0.5 {
                self.current_command = Some(PITCH_UP);
                return;
            }
        }

        // Yaw: RightStickX (twist clockwise/counter-clockwise)
        if let Some(yaw) = self.axes.get(&Axis::RightStickX) {
            if *yaw > 0.5 {
                self.current_command = Some(YAW_RIGHT);
                return;
            } else if *yaw < -0.5 {
                self.current_command = Some(YAW_LEFT);
                return;
            }
        }

        // If any button is pressed, we use the EXIT command.
        if self.buttons.values().any(|&v| v == 1.0) {
            self.current_command = Some(EXIT);
            return;
        }

        self.current_command = Some(NEUTRAL);
    }

    /// Converts the current joystick state into a Message.
    pub fn to_message(&self) -> Option<Message> {
        if let Some(command) = self.current_command {
            let scale = 10000.0;
            let value: i16 = match command {
                LIFT_UP | LIFT_DOWN => self.axes.get(&Axis::LeftStickY)
                    .map(|&v| (v * scale) as i16)
                    .unwrap_or(0),
                ROLL_RIGHT | ROLL_LEFT => self.axes.get(&Axis::LeftStickX)
                    .map(|&v| (v * scale) as i16)
                    .unwrap_or(0),
                PITCH_DOWN | PITCH_UP => self.axes.get(&Axis::RightStickY)
                    .map(|&v| (v * scale) as i16)
                    .unwrap_or(0),
                YAW_RIGHT | YAW_LEFT => self.axes.get(&Axis::RightStickX)
                    .map(|&v| (v * scale) as i16)
                    .unwrap_or(0),
                EXIT | NEUTRAL => 0,
                _ => 0,
            };
            Some(Message { command, value })
        } else {
            None
        }
    }
}

pub fn get_command_name(command: i16) -> &'static str {
    match command {
        LIFT_UP => "LIFT_UP",
        LIFT_DOWN => "LIFT_DOWN",
        ROLL_RIGHT => "ROLL_RIGHT",
        ROLL_LEFT => "ROLL_LEFT",
        PITCH_DOWN => "PITCH_DOWN",
        PITCH_UP => "PITCH_UP",
        YAW_RIGHT => "YAW_RIGHT",
        YAW_LEFT => "YAW_LEFT",
        EXIT => "EXIT",
        NEUTRAL => "NEUTRAL",
        _ => "UNKNOWN",
    }
}

/// Serializes any serializable data, appends a checksum and newline.
fn serialize_message<T: Serialize>(data: &T) -> Vec<u8> {
    let mut serialized = to_stdvec(data).unwrap();
    let checksum = calculate_checksum(&serialized);
    serialized.push(checksum); // Append checksum
    serialized.push(b'\n');    // Append newline (not included in checksum)

    serialized
}

fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &byte| acc.wrapping_add(byte))
}

pub fn read_joystick_ui(
    gilrs: Arc<Mutex<Gilrs>>,
    mut serial: impl Write,
    shared_state: Arc<Mutex<JoystickState>>,
) {
    loop {
        // Lock the gilrs context for event polling.
        let mut gilrs = gilrs.lock().unwrap();
        while let Some(GilrsEvent { event, .. }) = gilrs.next_event() {
            {
                // Update the shared joystick state.
                let mut state = shared_state.lock().unwrap();
                match event {
                    EventType::ButtonPressed(button, _) => {
                        state.buttons.insert(button, 1.0);
                    }
                    EventType::ButtonReleased(button, _) => {
                        state.buttons.insert(button, 0.0);
                    }
                    EventType::AxisChanged(axis, value, _) => {
                        state.axes.insert(axis, value);
                    }
                    _ => {}
                }
                state.map_to_command();

                // Generate a new message from the updated state.
                if let Some(new_message) = state.to_message() {
                    // Compare with the last sent message.
                    if state.last_message.as_ref() != Some(&new_message) {
                        let command_name = get_command_name(new_message.command);
                        println!("Sending Command: {}, Value: {}", command_name, new_message.value);
                        let serialized = serialize_message(&new_message);
                        println!("Sending bytes to drone: {:?}\n", serialized);
                        serial.write_all(&serialized).unwrap();
                        // Update the last_message with the new one.
                        state.last_message = Some(new_message);
                    }
                }
            }
        }
        // Release gilrs lock before next iteration.
        drop(gilrs);
    }
}
