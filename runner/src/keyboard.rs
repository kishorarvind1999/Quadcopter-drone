use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use crossterm::event::{self, Event, KeyCode};

/// Stores the current state of keyboard keys.
#[derive(Debug, Default)]
pub struct KeyboardState {
    keys: HashMap<KeyCode, bool>, // KeyCode -> pressed (true) or released (false)
}

impl KeyboardState {
    /// Prints the current keyboard state and the active command.
    pub fn print_state(&self) {
        if let Some(command) = self.map_to_command() {
            println!("Active Command: {}", command);
            println!("Keyboard State: {:?}", self);
        }
    }

    /// Maps keyboard inputs to drone commands.
    fn map_to_command(&self) -> Option<&'static str> {
        if self.keys.get(&KeyCode::Char('w')).copied().unwrap_or(false) {
            return Some("lift_up");
        }
        if self.keys.get(&KeyCode::Char('s')).copied().unwrap_or(false) {
            return Some("lift_down");
        }
        if self.keys.get(&KeyCode::Char('a')).copied().unwrap_or(false) {
            return Some("roll_left");
        }
        if self.keys.get(&KeyCode::Char('d')).copied().unwrap_or(false) {
            return Some("roll_right");
        }
        if self.keys.get(&KeyCode::Char('i')).copied().unwrap_or(false) {
            return Some("pitch_up");
        }
        if self.keys.get(&KeyCode::Char('k')).copied().unwrap_or(false) {
            return Some("pitch_down");
        }
        if self.keys.get(&KeyCode::Char('j')).copied().unwrap_or(false) {
            return Some("yaw_left");
        }
        if self.keys.get(&KeyCode::Char('l')).copied().unwrap_or(false) {
            return Some("yaw_right");
        }

        None
    }
}

/// Reads keyboard input and maintains state.
pub fn read_keyboard() {
    let mut keyboard_state = KeyboardState::default();

    loop {
        if event::poll(Duration::from_millis(50)).unwrap() {
            if let Event::Key(key_event) = event::read().unwrap() {
                match key_event.code {
                    KeyCode::Char('w') | KeyCode::Char('s') | KeyCode::Char('a') | KeyCode::Char('d')
                    | KeyCode::Char('i') | KeyCode::Char('k') | KeyCode::Char('j') | KeyCode::Char('l') => {
                        keyboard_state.keys.insert(key_event.code, key_event.modifiers.is_empty());
                    }
                    _ => {}
                }

                keyboard_state.print_state();
            }
        }

        thread::sleep(Duration::from_millis(50));
    }
}