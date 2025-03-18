use crate::constants::{LIFT_UP, LIFT_NEUTRAL, ROLL_RIGHT, ROLL_LEFT, PITCH_DOWN, PITCH_UP, YAW_RIGHT, YAW_LEFT, EXIT, NEUTRAL, NO_JOYSTICK_CONNECTED, ACKNOWLEDGE_MESSAGE};
use crate::comms::{serialize_message, Message};
use gilrs::{Axis, Button, Event as GilrsEvent, EventType, Gilrs};
use std::collections::HashMap;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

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
    fn map_to_command(&mut self) {
        // If any button is pressed, use the EXIT command.
        if self.buttons.values().any(|&v| v == 1.0) {
            self.current_command = Some(EXIT);
            return;
        }
        
        // Check that all non-throttle axes and buttons are in their deadzones.
        let others_neutral = self.axes.iter()
            .filter(|(axis, _)| **axis != Axis::Unknown) // ignore throttle axis
            .all(|(_, &v)| v.abs() < 0.1)
            && self.buttons.values().all(|&v| v == 0.0);

        // If all non-throttle inputs are neutral and throttle is not even present,
        // then the overall state is NEUTRAL.
        if others_neutral && !self.axes.contains_key(&Axis::Unknown) {
            self.current_command = Some(NEUTRAL);
            return;
        }

        // Process non-throttle axes first.

        // Pitch: LeftStickY (forward/backward)
        if let Some(&pitch) = self.axes.get(&Axis::LeftStickY) {
            if pitch > 0.3 {
                self.current_command = Some(PITCH_DOWN);
                return;
            } else if pitch < -0.3 {
                self.current_command = Some(PITCH_UP);
                return;
            }
        }

        // Roll: LeftStickX (left/right)
        if let Some(&roll) = self.axes.get(&Axis::LeftStickX) {
            if roll > 0.3 {
                self.current_command = Some(ROLL_RIGHT);
                return;
            } else if roll < -0.3 {
                self.current_command = Some(ROLL_LEFT);
                return;
            }
        }

        // Yaw: RightZ (twist clockwise/counter-clockwise)
        if let Some(&yaw) = self.axes.get(&Axis::RightZ) {
            if yaw > 0.3 {
                self.current_command = Some(YAW_RIGHT);
                return;
            } else if yaw < -0.3 {
                self.current_command = Some(YAW_LEFT);
                return;
            }
        }

        // Now, if none of the non-throttle axes are active,
        // process throttle (Axis::Unknown) input.
        if let Some(&throttle) = self.axes.get(&Axis::Unknown) {
            // Only use throttle if pitch, roll, and yaw are in their deadzones.
            let pitch_neutral = self.axes.get(&Axis::LeftStickY).map(|&v| v.abs() < 0.1).unwrap_or(true);
            let roll_neutral  = self.axes.get(&Axis::LeftStickX).map(|&v| v.abs() < 0.1).unwrap_or(true);
            let yaw_neutral   = self.axes.get(&Axis::RightZ).map(|&v| v.abs() < 0.1).unwrap_or(true);
            if pitch_neutral && roll_neutral && yaw_neutral {
                // When moving the lift axis to its "zero" region,
                // send LIFT_NEUTRAL. Otherwise, send LIFT_UP.
                if throttle >= 0.85 && throttle <= 1.0 {
                    self.current_command = Some(LIFT_NEUTRAL);
                } else {
                    self.current_command = Some(LIFT_UP);
                }
                return;
            }
        }

        // If no condition matches, default to NEUTRAL.
        self.current_command = Some(NEUTRAL);
    }

    /// Converts the current joystick state into a Message.
    pub fn to_message(&self) -> Option<Message> {
        if let Some(command) = self.current_command {
            let value: i16 = match command {
                    LIFT_UP => {
                        if let Some(throttle) = self.axes.get(&Axis::Unknown) {
                            let inverted = -*throttle;
                            let normalized = (inverted + 1.0) / 2.0; // Normalize to [0,1]
                    
                            let throttle_value = if normalized < 0.2 {
                                200.0 * (normalized / 0.2) // Reach 200 faster
                            } else {
                                200.0 + (normalized - 0.2) / 0.80 * 200.0 // Spread 200-400 over remaining range
                            };
                    
                            throttle_value as i16
                        } else {
                            0
                        }
                    },
                
                    ROLL_RIGHT | ROLL_LEFT => self
                    .axes
                    .get(&Axis::LeftStickX)
                    .map(|&v| {
                        if v.abs() < 0.3 {
                            0
                        } else {
                            let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
                            let mapped_value = if adjusted < 0.2 {
                                200.0 * (adjusted / 0.2) // Quickly scale first 200
                            } else {
                                200.0 + ((adjusted - 0.2) / 0.8 * 300.0)
                            };
                            if v > 0.0 {
                                mapped_value as i16
                            } else {
                                -mapped_value as i16
                            }
                        }
                    })
                    .unwrap_or(0),
                
                PITCH_DOWN | PITCH_UP => self
                    .axes
                    .get(&Axis::LeftStickY)
                    .map(|&v| {
                        if v.abs() < 0.3 {
                            0
                        } else {
                            let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
                            let mapped_value = if adjusted < 0.2 {
                                200.0 * (adjusted / 0.2) // Quickly scale first 200
                            } else {
                                200.0 + ((adjusted - 0.2) / 0.8 * 300.0)
                            };
                            if v > 0.0 {
                                -mapped_value as i16 
                            } else {
                                mapped_value as i16
                            }
                        }
                    })
                    .unwrap_or(0),
                

                YAW_RIGHT | YAW_LEFT => self
                .axes
                .get(&Axis::RightZ)
                .map(|&v| {
                    if v.abs() < 0.3 {
                        0
                    } else {
                        let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
                        let mapped_value = if adjusted < 0.2 {
                            200.0 * (adjusted / 0.2) // Quickly scale first 200
                        } else {
                            200.0 + ((adjusted - 0.2) / 0.8 * 300.0) // Spread remaining 300
                        };
                        if v > 0.0 {
                            mapped_value as i16
                        } else {
                            -mapped_value as i16
                        }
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
pub(crate) fn get_command_name_joystick(command: i16) -> &'static str {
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
    let acknowledge_interval = Duration::from_millis(100); //Send ack every 150 ms

    std::thread::sleep(Duration::from_secs(1)); //wait for 1s before sending commands over uart


    loop {
        // Check joystick connection periodically
        if last_check_time.elapsed() >= check_interval {
            let is_joystick_connected = is_joystick_connected(&gilrs);

            if !is_joystick_connected && joystick_was_connected {
                // Joystick was disconnected
                let no_joystick_message = Message {
                    command: NO_JOYSTICK_CONNECTED,
                    value: 0,
                };
                let serialized = serialize_message(&no_joystick_message);
                println!("No Joystick Connected: {:?}", serialized);
                serial.write_all(&serialized).unwrap();

                // Reset the joystick state
                let mut state = shared_state.lock().unwrap();
                state.buttons.clear();
                state.axes.clear();
                state.current_command = None;
                state.last_message = None;

                joystick_was_connected = false; // Update connection state
            } else if is_joystick_connected && !joystick_was_connected {
                // Joystick was reconnected
                joystick_was_connected = true; // Update connection state

                // Reinitialize joystick state after reconnect
                let mut state = shared_state.lock().unwrap();
                state.map_to_command(); // Re-evaluate joystick state

                let mut force_safe_mode = true;

                let throttle_neutral = state.axes.get(&Axis::Unknown).map(|&v| v >= 0.85 && v <= 1.0).unwrap_or(true);
                let pitch_neutral = state.axes.get(&Axis::LeftStickY).map(|&v| v.abs() < 0.1).unwrap_or(true);
                let roll_neutral  = state.axes.get(&Axis::LeftStickX).map(|&v| v.abs() < 0.1).unwrap_or(true);
                let yaw_neutral   = state.axes.get(&Axis::RightZ).map(|&v| v.abs() < 0.1).unwrap_or(true);

                if throttle_neutral && pitch_neutral && roll_neutral && yaw_neutral {
                    println!("All controls are neutral. Drone can now switch modes.");
                    force_safe_mode = false;
                } else {
                    println!("Joystick reconnected, but inputs are not neutral. Staying in SAFE mode.");
                    state.current_command = Some(NEUTRAL);
                }

                if let Some(neutral_message) = state.to_message() {
                    let serialized = serialize_message(&neutral_message);
                    serial.write_all(&serialized).unwrap();
                }

                state.last_message = if force_safe_mode {
                    Some(Message { command: NEUTRAL, value: 0 })
                } else {
                    None
                };
            }

            last_check_time = Instant::now();
        }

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
                    let command_name = get_command_name_joystick(new_message.command);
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

        // Send acknowledge message every 150 ms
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