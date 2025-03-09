use crate::constants::{LIFT_UP, LIFT_NEUTRAL, ROLL_RIGHT, ROLL_LEFT, PITCH_UP, PITCH_DOWN, YAW_RIGHT, YAW_LEFT, EXIT, NEUTRAL, ACKNOWLEDGE_MESSAGE, NO_JOYSTICK_CONNECTED};
use crate::comms::{serialize_message, Message};
use gilrs::{Axis, Button, Event as GilrsEvent, EventType, Gilrs};
use std::collections::HashMap;
use std::io::Write;
use std::sync::{Arc, Mutex};

/// current state of joystick buttons and axes.
#[derive(Debug, Default)]
pub struct JoystickState {
    pub buttons: HashMap<Button, f32>,
    pub axes: HashMap<Axis, f32>,
    pub current_command: Option<i16>,
    pub last_message: Option<Message>,
}

impl JoystickState {
    /// Maps joystick inputs to numeric drone commands and updates the current command.
    // Current problem is that we cannot change the throttle while any Pitch or yaw or roll is being hold..
    fn map_to_command(&mut self) {
        // If any button is pressed, use the EXIT command.
        if self.buttons.values().any(|&v| v == 1.0) {
            self.current_command = Some(EXIT);
            return;
        }
        
        // Check that all non-throttle axes and buttons are in their deadzones.
        let others_neutral = self.axes.iter()
            .filter(|(axis, _)| **axis != Axis::LeftStickY) // ignore throttle axis (LeftStickY)
            .all(|(_, &v)| v.abs() < 0.1)
            && self.buttons.values().all(|&v| v == 0.0);
    
        // If all non-throttle inputs are neutral and throttle is not even present,
        // then the overall state is NEUTRAL.
        if others_neutral && !self.axes.contains_key(&Axis::LeftStickY) {
            self.current_command = Some(NEUTRAL);
            return;
        }
    
        // Process non-throttle axes first.
    
        // Pitch: RightStickY (forward/backward)
        if let Some(&pitch) = self.axes.get(&Axis::LeftStickX) {
            if pitch > 0.4 {
                self.current_command = Some(PITCH_UP);
                return;
            } else if pitch < -0.4 {
                self.current_command = Some(PITCH_DOWN);
                return;
            }
        }
    
        // Roll: RightStickX (left/right)
        if let Some(&roll) = self.axes.get(&Axis::RightStickX) {
            if roll > 0.4 {
                self.current_command = Some(ROLL_RIGHT);
                return;
            } else if roll < -0.4 {
                self.current_command = Some(ROLL_LEFT);
                return;
            }
        }
    
        // Yaw: LeftStickX (twist clockwise/counter-clockwise)
        if let Some(&yaw) = self.axes.get(&Axis::RightStickY) {
            if yaw > 0.4 {
                self.current_command = Some(YAW_RIGHT);
                return;
            } else if yaw < -0.4 {
                self.current_command = Some(YAW_LEFT);
                return;
            }
        }
    
        // Now, process throttle (Axis::LeftStickY) input.
        if let Some(&throttle) = self.axes.get(&Axis::LeftStickY) {
            // If throttle is between 0.05 and 0.3, send LIFT_NEUTRAL.
            if throttle >= 0.05 && throttle <= 0.3 {
                self.current_command = Some(LIFT_NEUTRAL);
                return;
            }
            // If throttle is above 0.3, send LIFT_UP.
            else if throttle > 0.3 {
                self.current_command = Some(LIFT_UP);
                return;
            }
        }
        // If no other command is set, default to NEUTRAL.
        self.current_command = Some(NEUTRAL);
    }

/// Converts the current joystick state into a Message.
    pub fn to_message(&self) -> Option<Message> {
        if let Some(command) = self.current_command {
            let value: i16 = match command {
                // For lift, input from 0.3 to 1.0 maps linearly to 0 to 800.
                LIFT_UP => {
                    if let Some(throttle) = self.axes.get(&Axis::LeftStickY) {
                        // Invert the throttle value by multiplying by -1
                        // Map from [-1, 1] to [0, 800]:
                        // -1 (inverted) => 0, 0 => 400, 1 (inverted) => 800.
                        ((((throttle - 0.3) / 0.7) * 400.0) as i16)
                    } else {
                        0
                    }
                },
                // For non-lift axes, positive values: 0.4 -> 0, 1.0 -> 400.
                // Negative values: -0.4 -> 0, -1.0 -> -400.
                ROLL_RIGHT | ROLL_LEFT => self.axes.get(&Axis::RightStickX)
                    .map(|&v| {
                        if v >= 0.0 {
                            (((v - 0.4) / 0.6) * 400.0) as i16
                        } else {
                            -(((-v - 0.4) / 0.6) * 400.0) as i16
                        }
                    })
                    .unwrap_or(0),

                PITCH_DOWN | PITCH_UP => self.axes.get(&Axis::LeftStickX)
                    .map(|&v| {
                        if v >= 0.0 {
                            (((v - 0.4) / 0.6) * 400.0) as i16
                        } else {
                            -(((-v - 0.4) / 0.6) * 400.0) as i16
                        }
                    })
                    .unwrap_or(0),

                YAW_RIGHT | YAW_LEFT => self.axes.get(&Axis::RightStickY)
                    .map(|&v| {
                        if v >= 0.0 {
                            (((v - 0.4) / 0.6) * 400.0) as i16
                        } else {
                            -(((-v - 0.4) / 0.6) * 400.0) as i16
                        }
                    })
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

/// Function to get the command name from the command ID
pub(crate) fn get_command_name(command: i16) -> &'static str {
    match command {
        LIFT_UP => "LIFT_UP",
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
use std::time::{Duration, Instant};


/// Checks if any joystick is connected.
fn is_joystick_connected(gilrs: &Mutex<Gilrs>) -> bool {
    gilrs.lock().unwrap().gamepads().next().is_some()
}

// Reads joystick events, converts state to a Message, serializes it,
/// and sends it over the provided serial connection.
pub fn read_joystick_ui(
    gilrs: Arc<Mutex<Gilrs>>,
    mut serial: impl Write,
    shared_state: Arc<Mutex<JoystickState>>,
) {
    let mut last_check_time = Instant::now();
    let check_interval = Duration::from_secs(1); // Check joystick connection every second

    let mut joystick_was_connected = true; // Track if the joystick was previously connected
    let mut last_command_time = Instant::now();
    let command_interval = Duration::from_millis(10); // Send commands every 10 ms

    let mut last_acknowledge_time = Instant::now();
    let acknowledge_interval = Duration::from_millis(100); //Send ack every 100ms

    std::thread::sleep(Duration::from_secs(1)); //wait for 1s before sending commands over uart


    loop {
        // Check joystick connection periodically
        // if last_check_time.elapsed() >= check_interval {
            // let is_joystick_connected = is_joystick_connected(&gilrs);

            // if !is_joystick_connected && joystick_was_connected {
            //     // Joystick was disconnected
            //     let no_joystick_message = Message {
            //         command: NO_JOYSTICK_CONNECTED,
            //         value: 0,
            //     };
            //     let serialized = serialize_message(&no_joystick_message);
            //     println!("No Joystick Connected: {:?}", serialized);
            //     serial.write_all(&serialized).unwrap();
            //
            //     // Reset the joystick state
            //     let mut state = shared_state.lock().unwrap();
            //     state.buttons.clear();
            //     state.axes.clear();
            //     state.current_command = None;
            //     state.last_message = None;
            //
            //     joystick_was_connected = false; // Update connection state
            // } else if is_joystick_connected && !joystick_was_connected {
            //     // Joystick was reconnected
            //     joystick_was_connected = true; // Update connection state
            // }
            //
            // last_check_time = Instant::now();
        // }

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
            }
        }
        // Release gilrs lock before next iteration.
        drop(gilrs);

        // Send joystick commands every 10 ms
        if joystick_was_connected && last_command_time.elapsed() >= command_interval {
            let mut state = shared_state.lock().unwrap();
            if let Some(new_message) = state.to_message() {
                // Compare with the last sent message.
                if state.last_message.as_ref() != Some(&new_message) {
                    let command_name = get_command_name(new_message.command);
                    println!(
                        "Sending Command: {}, Value: {}",
                        command_name, new_message.value
                    );
                    let serialized = serialize_message(&new_message);
                    //println!("Sending bytes to drone: {:?}\n", serialized);
                    serial.write_all(&serialized).unwrap();
                    // Update the last_message with the new one.
                    state.last_message = Some(new_message);
                }
            }
            last_command_time = Instant::now();
        }

        // Send acknowledge message every 100 ms
        if last_acknowledge_time.elapsed() >= acknowledge_interval {
            let acknowledge_message = Message {
                command: ACKNOWLEDGE_MESSAGE,
                value: 0,
            };
            let serialized_acknowledge = serialize_message(&acknowledge_message);
            if let Err(e) = serial.write_all(&serialized_acknowledge) {
                eprintln!("Failed to send acknowledge message: {:?}", e);
            }
            last_acknowledge_time = Instant::now();
        }
    }
}