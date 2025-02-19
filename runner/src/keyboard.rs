use std::collections::HashMap;
use std::time::Duration;
use std::io::Write;
use crossterm::event::{self, Event, KeyCode};
use postcard::to_stdvec;
use serde::{Deserialize, Serialize};

/// Command mappings for keyboard (starting from 10)
const KB_SAFE_MODE: i16 = 10;
const KB_PANIC_MODE: i16 = 11;
const KB_TRIM_THROTTLE_UP: i16 = 12;
const KB_TRIM_THROTTLE_DOWN: i16 = 13;
const KB_TRIM_ROLL_LEFT: i16 = 14;
const KB_TRIM_ROLL_RIGHT: i16 = 15;
const KB_TRIM_PITCH_UP: i16 = 16;
const KB_TRIM_PITCH_DOWN: i16 = 17;
const KB_TRIM_YAW_LEFT: i16 = 18;
const KB_TRIM_YAW_RIGHT: i16 = 19;
const KB_TRIM_YAW_CONTROL_P_UP: i16 = 20;
const KB_TRIM_YAW_CONTROL_P_DOWN: i16 = 21;
const KB_TRIM_ROLL_PITCH_CONTROL_P_UP: i16 = 22;
const KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN: i16 = 23;
const KB_TRIM_ROLL_PITCH_CONTROL_D_UP: i16 = 24;
const KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN: i16 = 25;

/// Message struct for keyboard commands.
#[derive(Serialize, Deserialize, Debug)]
struct Message {
    command: i16,
    value: i16,
}

/// Stores the current state of keyboard keys.
#[derive(Debug, Default)]
pub struct KeyboardState {
    keys: HashMap<KeyCode, bool>, // KeyCode -> pressed (true) or released (false)
}

impl KeyboardState {
    /// Maps keyboard inputs to numeric drone commands.
    fn map_to_command(&self, key: KeyCode) -> Option<i16> {
        match key {
            KeyCode::Esc | KeyCode::Char(' ') => Some(KB_SAFE_MODE),
            KeyCode::Char('0') => Some(KB_SAFE_MODE),
            KeyCode::Char('1') => Some(KB_PANIC_MODE),
            KeyCode::Char('a') => Some(KB_TRIM_THROTTLE_UP),
            KeyCode::Char('z') => Some(KB_TRIM_THROTTLE_DOWN),
            KeyCode::Left => Some(KB_TRIM_ROLL_LEFT),
            KeyCode::Right => Some(KB_TRIM_ROLL_RIGHT),
            KeyCode::Up => Some(KB_TRIM_PITCH_UP),
            KeyCode::Down => Some(KB_TRIM_PITCH_DOWN),
            KeyCode::Char('q') => Some(KB_TRIM_YAW_LEFT),
            KeyCode::Char('w') => Some(KB_TRIM_YAW_RIGHT),
            KeyCode::Char('u') => Some(KB_TRIM_YAW_CONTROL_P_UP),
            KeyCode::Char('j') => Some(KB_TRIM_YAW_CONTROL_P_DOWN),
            KeyCode::Char('i') => Some(KB_TRIM_ROLL_PITCH_CONTROL_P_UP),
            KeyCode::Char('k') => Some(KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN),
            KeyCode::Char('o') => Some(KB_TRIM_ROLL_PITCH_CONTROL_D_UP),
            KeyCode::Char('l') => Some(KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN),
            _ => None,
        }
    }

    /// Converts a key press into a Message.
    pub fn to_message(&mut self, key: KeyCode) -> Option<Message> {
        // Mark the key as pressed
        self.keys.insert(key, true);
        
        // Map to a command if possible
        self.map_to_command(key).map(|command| Message {
            command,
            value: 10000, // Fixed intensity for keys
        })
    }

    /// Resets the state of the key after it is processed
    pub fn reset_key_state(&mut self, key: KeyCode) {
        self.keys.insert(key, false);
    }
}

/// Serializes the message and appends a checksum.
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
        KB_SAFE_MODE => "KB_SAFE_MODE",
        KB_PANIC_MODE => "KB_PANIC_MODE",
        KB_TRIM_THROTTLE_UP => "KB_TRIM_THROTTLE_UP",
        KB_TRIM_THROTTLE_DOWN => "KB_TRIM_THROTTLE_DOWN",
        KB_TRIM_ROLL_LEFT => "KB_TRIM_ROLL_LEFT",
        KB_TRIM_ROLL_RIGHT => "KB_TRIM_ROLL_RIGHT",
        KB_TRIM_PITCH_UP => "KB_TRIM_PITCH_UP",
        KB_TRIM_PITCH_DOWN => "KB_TRIM_PITCH_DOWN",
        KB_TRIM_YAW_LEFT => "KB_TRIM_YAW_LEFT",
        KB_TRIM_YAW_RIGHT => "KB_TRIM_YAW_RIGHT",
        KB_TRIM_YAW_CONTROL_P_UP => "KB_TRIM_YAW_CONTROL_P_UP",
        KB_TRIM_YAW_CONTROL_P_DOWN => "KB_TRIM_YAW_CONTROL_P_DOWN",
        KB_TRIM_ROLL_PITCH_CONTROL_P_UP => "KB_TRIM_ROLL_PITCH_CONTROL_P_UP",
        KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN => "KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN",
        KB_TRIM_ROLL_PITCH_CONTROL_D_UP => "KB_TRIM_ROLL_PITCH_CONTROL_D_UP",
        KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN => "KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN",
        _ => "UNKNOWN",
    }
}

/// Reads keyboard input and maintains state.
pub fn read_keyboard(mut serial: impl Write) {
    let mut keyboard_state = KeyboardState::default();

    loop {
        if event::poll(Duration::from_millis(50)).unwrap() {
            if let Event::Key(key_event) = event::read().unwrap() {
                if let Some(message) = keyboard_state.to_message(key_event.code) {
                    let command_name = get_command_name(message.command);
                    println!("Sending Command: {}, Value: {}", command_name, message.value);

                    let serialized = serialize_message(&message);
                    println!("Sending bytes to drone: {:?}\n", serialized);
                    serial.write_all(&serialized).unwrap();

                    // Reset the key state after processing
                    keyboard_state.reset_key_state(key_event.code);
                }
            }
        }
    }
}
