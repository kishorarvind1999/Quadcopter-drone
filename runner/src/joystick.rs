use crate::constants::{
    LIFT_UP, LIFT_NEUTRAL, ROLL_RIGHT, ROLL_LEFT, PITCH_UP, PITCH_DOWN, YAW_RIGHT, YAW_LEFT,
    EXIT, NEUTRAL, ACKNOWLEDGE_MESSAGE, NO_JOYSTICK_CONNECTED,
};
use crate::comms::{serialize_message, Message};
use gilrs::{Axis, Button, Event as GilrsEvent, EventType, Gilrs};
use std::collections::HashMap;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use crate::SerialData;

/// Current state of joystick buttons and axes.
/// The state now separates lift (throttle) commands from movement (pitch/roll/yaw).
#[derive(Debug, Default)]
pub struct JoystickState {
    pub buttons: HashMap<Button, f32>,
    pub axes: HashMap<Axis, f32>,
    /// Current movement command (pitch, roll, yaw, exit, or neutral).
    pub current_movement_command: Option<i16>,
    /// Current lift command (throttle-based).
    pub current_lift_command: Option<i16>,
    /// The last sent movement message.
    pub last_movement_message: Option<Message>,
    /// The last sent lift message.
    pub last_lift_message: Option<Message>,
}

impl JoystickState {
    /// Maps joystick inputs into two separate commands:
    /// one for lift (throttle) and one for movement (pitch/roll/yaw/exit).
    pub fn map_to_commands(&mut self) {
        // If any button is pressed, we override movement with EXIT.
        // println!("Joystick Axes: {:?}", self.axes); // Print the current state of the joystick axes
        
        if self.buttons.values().any(|&v| v == 1.0) {
            self.current_movement_command = Some(EXIT);
        } else {
            // Check non-throttle axes and buttons for movement.
            // Ignore throttle axis (LeftStickY) for movement.
            let others_neutral = self.axes.iter()
            .filter(|(axis, _)| **axis != Axis::Unknown) // ignore throttle axis
            .all(|(_, &v)| v.abs() < 0.1)
            && self.buttons.values().all(|&v| v == 0.0);

            // If all non-throttle inputs are neutral and throttle is not even present,
            // then the overall state is NEUTRAL.
            // MIGHT NEED TO DELETE THE SELF.axes.contains_key...
            if others_neutral {
                self.current_movement_command = Some(NEUTRAL);
            } else {
                // Pitch: LeftStickY (forward/backward)
                if let Some(&pitch) = self.axes.get(&Axis::LeftStickY) {
                    if pitch > 0.3 {
                        self.current_movement_command = Some(PITCH_DOWN);
                    } else if pitch < -0.3 {
                        self.current_movement_command = Some(PITCH_UP);
                    }
                }

                // Roll: LeftStickX (left/right)
                if let Some(&roll) = self.axes.get(&Axis::LeftStickX) {
                    if roll > 0.3 {
                        self.current_movement_command = Some(ROLL_RIGHT);
                    } else if roll < -0.3 {
                        self.current_movement_command = Some(ROLL_LEFT);
                    }
                }

                // Yaw: RightZ (twist clockwise/counter-clockwise)
                if let Some(&yaw) = self.axes.get(&Axis::RightZ) {
                    if yaw > 0.3 {
                        self.current_movement_command = Some(YAW_RIGHT);
                    } else if yaw < -0.3 {
                        self.current_movement_command = Some(YAW_LEFT);
                    }
                }
            }
        }

        // process throttle (Axis::Unknown) input.
        if let Some(&throttle) = self.axes.get(&Axis::Unknown) {
                // When moving the lift axis to its "zero" region,
                // send LIFT_NEUTRAL. Otherwise, send LIFT_UP.
                if throttle >= 0.85 && throttle <= 1.0 {
                    self.current_lift_command = Some(LIFT_NEUTRAL);
                } else {
                    self.current_lift_command = Some(LIFT_UP);
                }
        }
    }

    /// Converts the current lift state into a Message.
    /// For lift, the value is calculated from the throttle input.
    pub fn to_lift_message(&self) -> Option<Message> {
        if let Some(command) = self.current_lift_command {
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
                // LIFT_NEUTRAL and NEUTRAL are sent as 0.
                LIFT_NEUTRAL | NEUTRAL => 0,
                _ => 0,
            };
            Some(Message { command, value })
        } else {
            None
        }
    }

    /// Converts the current movement state into a Message.
    /// For movement commands, we use a linear mapping from the axis value to a range of 0..400.
    pub fn to_movement_message(&self) -> Option<Message> {
        if let Some(command) = self.current_movement_command {
            // For non-lift axes, the value is mapped from [0.4, 1.0] to 0..400 (or negative if reversed).
            let value: i16 = match command {
                // For pitch (using LeftStickX)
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

                // For EXIT or NEUTRAL, no value is needed.
                EXIT | NEUTRAL => 0,
                _ => 0,
            };

            Some(Message { command, value })
        } else {
            None
        }
    }

    // /// Converts the current joystick state into a Message.
    // pub fn to_message(&self) -> Option<Message> {
    //     if let Some(command) = self.current_command {
    //         let value: i16 = match command {
    //                 LIFT_UP => {
    //                     if let Some(throttle) = self.axes.get(&Axis::Unknown) {
    //                         let inverted = -*throttle;
    //                         let normalized = (inverted + 1.0) / 2.0; // Normalize to [0,1]
                    
    //                         let throttle_value = if normalized < 0.2 {
    //                             200.0 * (normalized / 0.2) // Reach 200 faster
    //                         } else {
    //                             200.0 + (normalized - 0.2) / 0.80 * 200.0 // Spread 200-400 over remaining range
    //                         };
                    
    //                         throttle_value as i16
    //                     } else {
    //                         0
    //                     }
    //                 },
                
    //                 ROLL_RIGHT | ROLL_LEFT => self
    //                 .axes
    //                 .get(&Axis::LeftStickX)
    //                 .map(|&v| {
    //                     if v.abs() < 0.3 {
    //                         0
    //                     } else {
    //                         let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
    //                         let mapped_value = if adjusted < 0.2 {
    //                             200.0 * (adjusted / 0.2) // Quickly scale first 200
    //                         } else {
    //                             200.0 + ((adjusted - 0.2) / 0.8 * 300.0)
    //                         };
    //                         if v > 0.0 {
    //                             mapped_value as i16
    //                         } else {
    //                             -mapped_value as i16
    //                         }
    //                     }
    //                 })
    //                 .unwrap_or(0),
                
    //             PITCH_DOWN | PITCH_UP => self
    //                 .axes
    //                 .get(&Axis::LeftStickY)
    //                 .map(|&v| {
    //                     if v.abs() < 0.3 {
    //                         0
    //                     } else {
    //                         let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
    //                         let mapped_value = if adjusted < 0.2 {
    //                             200.0 * (adjusted / 0.2) // Quickly scale first 200
    //                         } else {
    //                             200.0 + ((adjusted - 0.2) / 0.8 * 300.0)
    //                         };
    //                         if v > 0.0 {
    //                             -mapped_value as i16 
    //                         } else {
    //                             mapped_value as i16
    //                         }
    //                     }
    //                 })
    //                 .unwrap_or(0),
                

    //             YAW_RIGHT | YAW_LEFT => self
    //             .axes
    //             .get(&Axis::RightZ)
    //             .map(|&v| {
    //                 if v.abs() < 0.3 {
    //                     0
    //                 } else {
    //                     let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
    //                     let mapped_value = if adjusted < 0.2 {
    //                         200.0 * (adjusted / 0.2) // Quickly scale first 200
    //                     } else {
    //                         200.0 + ((adjusted - 0.2) / 0.8 * 300.0) // Spread remaining 300
    //                     };
    //                     if v > 0.0 {
    //                         mapped_value as i16
    //                     } else {
    //                         -mapped_value as i16
    //                     }
    //                 }
    //             })
    //             .unwrap_or(0),
    //             EXIT | NEUTRAL => 0,
    //             _ => 0,
    //         };

    //         Some(Message { command, value })
    //     } else {
    //         None
    //     }
    // }   
}

/// Function to get the command name from the command ID.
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
        LIFT_NEUTRAL => "LIFT_NEUTRAL",
        _ => "UNKNOWN",
    }
}

/// Checks if any joystick is connected.
fn is_joystick_connected(gilrs: &Mutex<Gilrs>) -> bool {
    gilrs.lock().unwrap().gamepads().next().is_some()
}


/// Reads joystick events, converts state to Messages, serializes them,
/// and sends them over the provided serial connection.
/// IMPORTANT: For NEUTRAL and LIFT_NEUTRAL, the messages will be re‑sent every 40 ms
/// until an acknowledgment is received from the control loop.
pub fn read_joystick_ui(
    gilrs: Arc<Mutex<Gilrs>>,
    mut serial: impl Write,
    shared_state: Arc<Mutex<JoystickState>>,
    serial_data: Arc<Mutex<SerialData>>,
) {
    let mut last_check_time = Instant::now();
    let check_interval = Duration::from_secs(1); // Check joystick connection every second

    let mut joystick_was_connected = true; // Track if the joystick was previously connected
    let mut last_command_time = Instant::now();
    let command_interval = Duration::from_millis(10); // Send non-critical commands every 10 ms

    let mut re_sending_fix = false; // The first Lift_neutral and Neutral are stuck

    // Use separate timers for re-sending critical messages (every 40 ms)
    let mut last_resend_time_movement = Instant::now();
    let mut last_resend_time_movement_exit = Instant::now();

    let mut last_resend_time_lift = Instant::now();
    let critical_resend_interval = Duration::from_millis(40);

    let mut last_acknowledge_time = Instant::now();
    let acknowledge_interval = Duration::from_millis(300); // Send ack every 300 ms

    let mut ack_has_been_sent = false;
    let mut last_resend_time_ack = Instant::now();
    let critical_resend_interval_ack = Duration::from_millis(30);

    std::thread::sleep(Duration::from_secs(1)); // wait for 1s before sending commands over UART

    loop {
        // Check joystick connection periodically.
        if last_check_time.elapsed() >= check_interval {
            let is_connected = is_joystick_connected(&gilrs);
            if !is_connected && joystick_was_connected {
                // Joystick was disconnected.
                let no_joystick_message = Message {
                    command: NO_JOYSTICK_CONNECTED,
                    value: 0,
                };
                let serialized = serialize_message(&no_joystick_message);
                println!("No Joystick Connected: {:?}", serialized);
                serial.write_all(&serialized).unwrap();

                // Reset the joystick state.
                let mut state = shared_state.lock().unwrap();
                state.buttons.clear();
                state.axes.clear();
                state.current_movement_command = None;
                state.current_lift_command = None;
                state.last_movement_message = None;
                state.last_lift_message = None;

                joystick_was_connected = false;
            } else if is_connected && !joystick_was_connected {
                // Joystick was reconnected.
                joystick_was_connected = true;
                let mut state = shared_state.lock().unwrap();

                // Clear any existing state
                state.buttons.clear();
                state.axes.clear();

                // Bypass normal command mapping and force specific commands
                println!("Joystick reconnected. Forcing LIFT 400 and PITCH 400 to require re-positioning.");

                // Create and send forced lift command
                let forced_lift = Message {
                    command: LIFT_UP,
                    value: 400,
                };
                state.last_lift_message = Some(forced_lift);

                // Create and send forced pitch command
                let forced_pitch = Message {
                    command: PITCH_UP,
                    value: 400,
                };
                state.last_movement_message = Some(forced_pitch);

                // Set current commands to match what we just sent
                state.current_lift_command = Some(LIFT_UP);
                state.current_movement_command = Some(PITCH_UP);

                // Force the axes to values that would produce these commands
                // This ensures subsequent map_to_commands() calls will maintain these commands
                // until the user actually moves the sticks
                state.axes.insert(Axis::LeftStickY, 1.0); // Full throttle for LIFT_UP
                state.axes.insert(Axis::LeftStickX, 1.0); // Full right for PITCH_UP
            }

            last_check_time = Instant::now();
        }

        // Poll joystick events.
        {
            let mut gilrs = gilrs.lock().unwrap();
            while let Some(GilrsEvent { event, .. }) = gilrs.next_event() {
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
                state.map_to_commands();
            }
        } // Release gilrs lock.

        // Send commands every 10 ms if a joystick is connected.
        if joystick_was_connected && last_command_time.elapsed() >= command_interval {
            let mut state = shared_state.lock().unwrap();

            // Handle movement commands.
            if let Some(new_movement) = state.to_movement_message() {
                let mut serial_data = serial_data.lock().unwrap();
                let ack_received = serial_data.ack_neutral; // assuming ack_neutral is related to movement
                let ack_received_exit = serial_data.ack_exit_joystick;

                if new_movement.command == NEUTRAL {
                    // Only send NEUTRAL if the last message was NOT NEUTRAL
                    if state.last_movement_message.as_ref().map(|m| m.command) != Some(NEUTRAL) {
                        // println!("Sending Movement Neutral for the first time.");
                        let serialized = serialize_message(&new_movement);
                        serial.write_all(&serialized).unwrap();
                        state.last_movement_message = Some(new_movement);
                        last_resend_time_movement = Instant::now();
                    }
                    // Resend only if we haven't received an ACK
                    else if !ack_received
                        && re_sending_fix
                        && last_resend_time_movement.elapsed() >= critical_resend_interval
                    {
                        println!("Re-sending Movement Neutral due to no ACK.");
                        let serialized = serialize_message(&new_movement);
                        serial.write_all(&serialized).unwrap();
                        last_resend_time_movement = Instant::now();
                        last_acknowledge_time = Instant::now();
                    }
                } else if new_movement.command == EXIT {
                    // Only send EXIT if the last message was not EXIT
                    if state.last_movement_message.as_ref().map(|m| m.command) != Some(EXIT) {
                        // println!("Sending Movement EXIT for the first time.");
                        let serialized = serialize_message(&new_movement);
                        serial.write_all(&serialized).unwrap();
                        state.last_movement_message = Some(new_movement);
                        last_resend_time_movement_exit = Instant::now();
                    }
                    // Resend only if we haven't received an ACK
                    else if !ack_received_exit
                        && last_resend_time_movement_exit.elapsed() >= critical_resend_interval
                    {
                        println!("Re-sending Movement EXIT due to no ACK.");
                        let serialized = serialize_message(&new_movement);
                        serial.write_all(&serialized).unwrap();
                        last_resend_time_movement_exit = Instant::now();
                        last_acknowledge_time = Instant::now();
                    }
                }
                // If it's a different movement command, send it normally
                else if state.last_movement_message.as_ref() != Some(&new_movement) {
                    serial_data.ack_neutral = false; // Reset ack_neutral when switching movement command
                    serial_data.ack_exit_joystick = false; // Reset ack_exit_joystick when switching movement command
                    re_sending_fix = true; // fix the first neutral problem
                    let command_name = get_command_name_joystick(new_movement.command);
                    println!(
                        "Sending Movement Command: {}, Value: {}",
                        command_name, new_movement.value
                    );
                    let serialized = serialize_message(&new_movement);
                    serial.write_all(&serialized).unwrap();
                    state.last_movement_message = Some(new_movement);
                    last_acknowledge_time = Instant::now();
                }
            }

            // Handle lift commands.
            if let Some(new_lift) = state.to_lift_message() {
                let mut serial_data = serial_data.lock().unwrap();
                let ack_received = serial_data.ack_lift_neutral;

                if new_lift.command == LIFT_NEUTRAL {
                    // println!("ACK Lift Neutral status every loop: {}", ack_received);

                    // Only send LIFT_NEUTRAL if the last message was NOT LIFT_NEUTRAL
                    if state.last_lift_message.as_ref().map(|m| m.command) != Some(LIFT_NEUTRAL) {
                        // ack_received = false;
                        // println!("Sending Lift Neutral for the first time.");
                        let serialized = serialize_message(&new_lift);
                        serial.write_all(&serialized).unwrap();
                        state.last_lift_message = Some(new_lift);
                        last_resend_time_lift = Instant::now();
                    }
                    // Resend only if we haven't received an ACK
                    else if !ack_received
                        && re_sending_fix
                        && last_resend_time_lift.elapsed() >= critical_resend_interval
                    {
                        // count += 1;
                        println!("Re-sending Lift Neutral due to no ACK.");
                        // print!("new_lift {:?} and count {}", new_lift, count);
                        let serialized = serialize_message(&new_lift);
                        serial.write_all(&serialized).unwrap();
                        last_resend_time_lift = Instant::now();
                        last_acknowledge_time = Instant::now();
                    }
                }
                // If it's a different lift command, send it normally
                else if state.last_lift_message.as_ref() != Some(&new_lift) {
                    serial_data.ack_lift_neutral = false; // Reset ack_lift_neutral when switching lift command
                    re_sending_fix = true; // Fix the first lift_neutral problem
                    let command_name = get_command_name_joystick(new_lift.command);
                    println!(
                        "Sending Lift Command: {}, Value: {}",
                        command_name, new_lift.value
                    );
                    let serialized = serialize_message(&new_lift);
                    serial.write_all(&serialized).unwrap();
                    state.last_lift_message = Some(new_lift);
                    last_acknowledge_time = Instant::now();
                }
            }

            last_command_time = Instant::now();
        }

        let mut serial_data = serial_data.lock().unwrap();
        if serial_data.acknowledgement {
            // println!("ACK received. Resetting ACK state.");
            ack_has_been_sent = false;
            serial_data.acknowledgement = false;
        }

        // Resend if no ACK and it's time.
        if !ack_has_been_sent && last_acknowledge_time.elapsed() >= acknowledge_interval {
            // First time sending or sending a new ACK
            ack_has_been_sent = true;
            let acknowledge_message = Message {
                command: ACKNOWLEDGE_MESSAGE,
                value: 0,
            };
            let serialized_ack = serialize_message(&acknowledge_message);
            if let Err(e) = serial.write_all(&serialized_ack) {
                eprintln!("Failed to send acknowledge message: {:?}", e);
            }
            last_acknowledge_time = Instant::now();
            last_resend_time_ack = Instant::now();
        } else if ack_has_been_sent
            && last_resend_time_ack.elapsed() >= critical_resend_interval_ack
        {
            // If an ACK was sent but not received, resend it.
            println!("Re-sending due to no ACK.");
            let acknowledge_message = Message {
                command: ACKNOWLEDGE_MESSAGE,
                value: 0,
            };
            let serialized_ack = serialize_message(&acknowledge_message);
            if let Err(e) = serial.write_all(&serialized_ack) {
                eprintln!("Failed to re-send acknowledge message: {:?}", e);
            }
            last_acknowledge_time = Instant::now();
            last_resend_time_ack = Instant::now();
        }
    }
}
