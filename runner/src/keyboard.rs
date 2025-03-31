use crate::constants::{KB_SAFE_MODE, KB_PANIC_MODE, KB_TRIM_THROTTLE_UP, KB_TRIM_THROTTLE_DOWN, KB_TRIM_ROLL_LEFT, KB_TRIM_ROLL_RIGHT, KB_TRIM_PITCH_UP, KB_TRIM_PITCH_DOWN
                       , KB_TRIM_YAW_LEFT, KB_TRIM_YAW_RIGHT, KB_TRIM_YAW_CONTROL_P_UP, KB_TRIM_YAW_CONTROL_P_DOWN, KB_TRIM_ROLL_PITCH_CONTROL_P_UP, KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN, KB_TRIM_ROLL_PITCH_CONTROL_D_UP
                       , KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN, MANUAL_MODE};
use crate::comms::{serialize_message, Message};
use crossterm::event::{self, Event, KeyCode};
use std::collections::HashMap;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// Current state of keyboard keys.
#[derive(Debug, Default)]
pub struct KeyboardState {
    pub keys: HashMap<KeyCode, bool>, // KeyCode -> pressed (true) or released (false)
}

impl KeyboardState {
    /// Maps keyboard inputs to numeric drone commands.
    pub fn map_to_command(&self, key: KeyCode) -> Option<i16> {
        match key {
            KeyCode::Esc | KeyCode::Char(' ') => Some(KB_PANIC_MODE),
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
            KeyCode::Char('m') => Some(MANUAL_MODE),
            _ => None,
        }
    }

    /// Converts a key press into a Message.
    pub fn to_message(&mut self, key: KeyCode) -> Option<Message> {
        // Mark the key as pressed.
        self.keys.insert(key, true);

        let value = match key {
            KeyCode::Char('a') | KeyCode::Right | KeyCode::Up | KeyCode::Char('w') => 75,  // Up and Right are positive
            KeyCode::Char('z') | KeyCode::Left | KeyCode::Down | KeyCode::Char('q') => -75, // Down and Left are negative
            _ => 0,
        };

        self.map_to_command(key).map(|command| Message { command, value })
    }


    /// Resets the state of the key after processing.
    pub fn reset_key_state(&mut self, key: KeyCode) {
        self.keys.insert(key, false);
    }
}

/// Function to get the command name from the command ID
pub fn get_command_name_keyboard(command: i16) -> &'static str {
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
        MANUAL_MODE => "KB_MANUAL_MODE",
        _ => "UNKNOWN",
    }
}

/// Keyboard reading loop that updates a shared KeyboardState.
pub fn read_keyboard_ui(mut serial: impl Write, shared_state: Arc<Mutex<KeyboardState>>) {
    loop {
        if event::poll(Duration::from_millis(50)).unwrap() {
            if let Event::Key(key_event) = event::read().unwrap() {
                let mut kb_state = shared_state.lock().unwrap();
                if let Some(message) = kb_state.to_message(key_event.code) {
                    let command_name = get_command_name_keyboard(message.command);
                    println!(
                        "Sending Command: {}, Value: {}",
                        command_name, message.value
                    );
                    let serialized = serialize_message(&message);
                    println!("Sending bytes to drone: {:?}\n", serialized);
                    serial.write_all(&serialized).unwrap();
                }
                kb_state.reset_key_state(key_event.code);
            }
        }
    }
}
