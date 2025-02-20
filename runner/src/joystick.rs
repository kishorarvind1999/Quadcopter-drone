use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::io::Write;

use gilrs::{Gilrs, Event as GilrsEvent, Axis, Button, EventType};
use postcard::to_stdvec;
use serde::{Deserialize, Serialize};

/// Command mappings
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

/// New Message struct containing the command and a scaled axis value.
#[derive(Serialize, Deserialize, Debug)]
struct Message {
    command: i16,
    value: i16,
}

/// Stores the current state of joystick buttons and axes.
#[derive(Debug, Default)]
pub struct JoystickState {
    buttons: HashMap<Button, f32>, // Button -> pressed (1.0) or released (0.0)
    axes: HashMap<Axis, f32>,      // Axis -> position value (-1.0 to 1.0)
    current_command: Option<i16>,  // Current active command as a number
    last_command: Option<i16>,     // Track last command to detect transitions
}

impl JoystickState {
    /// Maps joystick inputs to numeric drone commands and updates the current command.
    fn map_to_command(&mut self) {
        let is_initial_position = self.axes.values().all(|&value| value.abs() < 0.1)
            && self.buttons.values().all(|&value| value == 0.0);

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

        // Abort/Exit: Triggered when any button is pressed
        if self.buttons.values().any(|&value| value == 1.0) {
            self.current_command = Some(EXIT);
            return;
        }

        self.current_command = Some(NEUTRAL);
    }

    /// Prints the current joystick state.
    pub fn print_state(&self) {
        println!("Joystick State: {:?}", self);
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

            Some(Message {
                command,
                value,
            })
        } else {
            None
        }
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

/// Function to get the command name from the command ID
fn get_command_name(command: i16) -> &'static str {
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

/// Reads joystick events, converts state to a Message, serializes it,
/// and sends it over the provided serial connection.
pub fn read_joystick(gilrs: Arc<Mutex<Gilrs>>, mut serial: impl Write) {
    let mut joystick_state = JoystickState::default();

    loop {
        let mut gilrs = gilrs.lock().unwrap();

        while let Some(GilrsEvent { event, .. }) = gilrs.next_event() {
            match event {
                EventType::ButtonPressed(button, _) => {
                    joystick_state.buttons.insert(button, 1.0);
                    // joystick_state.print_state();

                }
                EventType::ButtonReleased(button, _) => {
                    joystick_state.buttons.insert(button, 0.0);
                    // joystick_state.print_state();

                }
                EventType::AxisChanged(axis, value, _) => {
                    joystick_state.axes.insert(axis, value);
                    // joystick_state.print_state();
                }
                _ => {}
            }

            joystick_state.map_to_command();

            // Ensure a "neutral" message is sent when transitioning to no command
            if joystick_state.current_command != joystick_state.last_command {
                if let Some(message) = joystick_state.to_message() {
                    let command_name = get_command_name(message.command);
                    println!(
                        "Sending Command: {}, Value: {}",
                        command_name, message.value
                    );

                    let serialized = serialize_message(&message);
                    println!("Sending bytes to drone: {:?}\n", serialized);
                    serial.write_all(&serialized).unwrap();
                }
                joystick_state.last_command = joystick_state.current_command;
            }
        }

        drop(gilrs);
    }
}
