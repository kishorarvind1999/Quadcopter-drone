use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use gilrs::{Gilrs, Event, Axis, Button, EventType};

/// Stores the current state of joystick buttons and axes.
#[derive(Debug, Default)]
pub struct JoystickState {
    buttons: HashMap<Button, f32>, // Button -> pressed (1.0) or released (0.0)
    axes: HashMap<Axis, f32>,      // Axis -> position value (-1.0 to 1.0)
}

impl JoystickState {
    /// Prints the current joystick state and the active command.
    pub fn print_state(&self) {
        if let Some(command) = self.map_to_command() {
            println!("Active Command: {}", command);
        }
        println!("Joystick State: {:?}", self);
    }

    /// Maps joystick inputs to drone commands.
    fn map_to_command(&self) -> Option<&'static str> {
        // Throttle: LeftStickY (up/down)
        if let Some(throttle) = self.axes.get(&Axis::LeftStickY) {
            if *throttle > 0.5 {
                return Some("lift_up");
            } else if *throttle < -0.5 {
                return Some("lift_down");
            }
        }

        // Roll: LeftStickX (left/right)
        if let Some(roll) = self.axes.get(&Axis::LeftStickX) {
            if *roll > 0.5 {
                return Some("roll_right");
            } else if *roll < -0.5 {
                return Some("roll_left");
            }
        }

        // Pitch: RightStickY (forward/backward)
        if let Some(pitch) = self.axes.get(&Axis::RightStickY) {
            if *pitch > 0.5 {
                return Some("pitch_down");
            } else if *pitch < -0.5 {
                return Some("pitch_up");
            }
        }

        // Yaw: RightStickX (twist clockwise/counter-clockwise)
        if let Some(yaw) = self.axes.get(&Axis::RightStickX) {
            if *yaw > 0.5 {
                return Some("yaw_right");
            } else if *yaw < -0.5 {
                return Some("yaw_left");
            }
        }

        // Abort/Exit: Triggered when any button is pressed
        if self.buttons.values().any(|&value| value == 1.0) {
            return Some("abort/exit");
        }

        None
    }
}

/// Reads joystick input and maintains state.
pub fn read_joystick(gilrs: Arc<Mutex<Gilrs>>) {
    let mut joystick_state = JoystickState::default();

    loop {
        let mut gilrs = gilrs.lock().unwrap();

        while let Some(Event { id, event, time, .. }) = gilrs.next_event() {
            match event {
                EventType::ButtonPressed(button, _) => {
                    joystick_state.buttons.insert(button, 1.0);
                    joystick_state.print_state(); // Print state when a button is pressed
                }
                EventType::ButtonReleased(button, _) => {
                    joystick_state.buttons.insert(button, 0.0);
                    joystick_state.print_state(); // Print state when a button is released
                }
                EventType::AxisChanged(axis, value, _) => {
                    joystick_state.axes.insert(axis, value);
                    joystick_state.print_state(); // Print state when an axis changes
                }
                _ => {}
            }
        }

        drop(gilrs);
        thread::sleep(Duration::from_millis(50));
    }
}