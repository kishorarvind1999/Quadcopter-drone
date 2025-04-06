use crate::constants::{
    ACKNOWLEDGE_MESSAGE, EXIT, LIFT_NEUTRAL, LIFT_UP, NEUTRAL, NO_JOYSTICK_CONNECTED, PITCH_DOWN,
    PITCH_UP, ROLL_LEFT, ROLL_RIGHT, YAW_LEFT, YAW_RIGHT,
};
use crate::comms::{serialize_message, Message};
use gilrs::{Axis, Button, Event as GilrsEvent, EventType, Gilrs};
use std::collections::HashMap;
use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use crate::SerialData;

/// Represents the current state of joystick input,
/// separated into movement and lift commands for better control granularity.
#[derive(Debug)]
pub struct JoystickState {
    pub buttons: HashMap<Button, f32>,          // Button press values (0.0 to 1.0)
    pub axes: HashMap<Axis, f32>,               // Axis position values (-1.0 to 1.0)
    pub current_movement_command: Option<i16>,  // Active movement command (pitch/roll/yaw/exit)
    pub current_lift_command: Option<i16>,      // Active lift command (throttle)
    pub last_movement_message: Option<Message>, // Last sent movement message (for comparison)
    pub last_lift_message: Option<Message>,     // Last sent lift message (for comparison)
}

impl Default for JoystickState {
    fn default() -> Self {
        // Initialize default state with predefined lift and movement
        let mut state = Self {
            buttons: HashMap::new(),
            axes: HashMap::new(),
            current_movement_command: Some(PITCH_UP),
            current_lift_command: Some(LIFT_UP),
            last_movement_message: Some(Message {
                command: ROLL_RIGHT,
                value: 400,
            }),
            last_lift_message: Some(Message {
                command: LIFT_UP,
                value: 400,
            }),
        };

        // Set axes to positions that trigger the above commands
        state.axes.insert(Axis::LeftStickY, 1.0);  // Full throttle for LIFT_UP
        state.axes.insert(Axis::RightStickX, 1.0);  // Full right for Roll_Right
        state
    }
}

impl JoystickState {
    /// Maps joystick axes and buttons to appropriate movement and lift commands.
    /// Separates logic for throttle (lift) and directional movement (pitch, roll, yaw).
    pub fn map_to_commands(&mut self) {
        // If any button is fully pressed, trigger an EXIT command
        if self.buttons.values().any(|&v| v == 1.0) {
            self.current_movement_command = Some(EXIT);
        } else {
            // If all relevant axes/buttons are near neutral, send NEUTRAL
            let others_neutral = self.axes.iter()
            .filter(|(axis, _)| **axis != Axis::Unknown)
            .all(|(_, &v)| v.abs() < 0.2)
            && self.buttons.values().all(|&v| v == 0.0);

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

        // Process throttle input separately for lift.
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

    /// Converts the current lift command into a `Message`.
    /// Throttle axis is linearly mapped to a value between 0 and 400.
    pub fn to_lift_message(&self) -> Option<Message> {
        if let Some(command) = self.current_lift_command {
            let value: i16 = match command {
                LIFT_UP => {
                    if let Some(throttle) = self.axes.get(&Axis::Unknown) {
                        let inverted = -*throttle;
                        let normalized = (inverted + 1.0) / 2.0;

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
                LIFT_NEUTRAL | NEUTRAL => 0,
                _ => 0,
            };
            Some(Message { command, value })
        } else {
            None
        }
    }

    /// Converts the current movement command into a `Message`.
    /// Axis values are linearly scaled to ±400 based on direction and intensity.
    pub fn to_movement_message(&self) -> Option<Message> {
        if let Some(command) = self.current_movement_command {
            let value: i16 = match command {
                ROLL_RIGHT | ROLL_LEFT => self
                .axes
                .get(&Axis::LeftStickX)
                .map(|&v| {
                    if v.abs() < 0.3 {
                        0
                    } else {
                        let adjusted = ((v.abs() - 0.3) / 0.7).clamp(0.0, 1.0);
                        let mapped_value = if adjusted < 0.2 {
                            200.0 * (adjusted / 0.2)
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
                                200.0 * (adjusted / 0.2)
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
                            200.0 * (adjusted / 0.2) 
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

                EXIT | NEUTRAL => 0,
                _ => 0,
            };

            Some(Message { command, value })
        } else {
            None
        }
    }

}

/// Returns the string name of a joystick command based on its numeric ID.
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

/// Returns `true` if at least one joystick is connected.
fn is_joystick_connected(gilrs: &Mutex<Gilrs>) -> bool {
    gilrs.lock().unwrap().gamepads().next().is_some()
}


/// Reads joystick events, converts state to Messages, serializes them,
/// and sends them over the provided serial connection.
/// NEUTRAL and LIFT_NEUTRAL and EXIT and JOYSTICK_DISCONNECT messages are re-sent until acknowledged.
pub fn read_joystick_ui(
    gilrs: Arc<Mutex<Gilrs>>,
    mut serial: impl Write,
    shared_state: Arc<Mutex<JoystickState>>,
    serial_data: Arc<Mutex<SerialData>>,
) {
    // Timing and state setup
    let mut last_check_time = Instant::now(); 
    let check_interval = Duration::from_secs(1); // Joystick connection check every second

    let mut joystick_was_connected = true; // Track if the joystick was previously connected

    let mut last_command_time = Instant::now(); 
    let command_interval = Duration::from_millis(10); // Send non-critical commands every 10 ms

    let mut re_sending_fix = false; // For NEUTRAL/LIFT_NEUTRAL resend startup

    // Timers for critical message resends
    let mut last_resend_time_movement = Instant::now();
    let mut last_resend_time_movement_exit = Instant::now();
    let mut last_resend_time_lift = Instant::now();
    let critical_resend_interval = Duration::from_millis(30);

    // ACK resend tracking
    let mut last_acknowledge_time = Instant::now();
    let acknowledge_interval = Duration::from_millis(300); // Send ack every 300 ms
    let mut ack_has_been_sent = false;
    let mut last_resend_time_ack = Instant::now();
    let critical_resend_interval_ack = Duration::from_millis(30);

    // Disconnect resend logic
    let mut last_disconnect_resend_time = Instant::now();
    let disconnect_resend_interval = Duration::from_millis(50);
    let mut disconnect_message_sent = false;
    let mut waiting_for_disconnect_ack = false;

    std::thread::sleep(Duration::from_secs(1)); // Delay to let serial (Uart) settle 

    loop {
        // Check joystick connection every second
        if last_check_time.elapsed() >= check_interval {
            let is_connected = is_joystick_connected(&gilrs);
            if !is_connected && joystick_was_connected {
                // Joystick disconnected - send disconnect message and reset state
                let no_joystick_message = Message {
                    command: NO_JOYSTICK_CONNECTED,
                    value: 0,
                };
                let serialized = serialize_message(&no_joystick_message);
                println!("No Joystick Connected: {:?}", serialized);
                serial.write_all(&serialized).unwrap();

                // Set flags for resend logic
                disconnect_message_sent = true;
                waiting_for_disconnect_ack = true;
                last_disconnect_resend_time = Instant::now();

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
                // Joystick reconnected - send default re-initialization commands
                joystick_was_connected = true;
                let mut state = shared_state.lock().unwrap();

                // Reset the acknowledgment flag
                {
                    let mut serial_data = serial_data.lock().unwrap();
                    serial_data.ack_joystick_disconnect = false;
                }

                // Reset disconnect flags
                disconnect_message_sent = false;
                waiting_for_disconnect_ack = false;

                // Clear any existing state
                state.buttons.clear();
                state.axes.clear();

                println!("Joystick reconnected. Forcing LIFT 400 and PITCH 400 to require re-positioning.");

                // Force re-initialization movement/lift commands
                let forced_lift = Message {
                    command: LIFT_UP,
                    value: 400,
                };
                state.last_lift_message = Some(forced_lift);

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

        // Handle joystick disconnect message resend logic
        if waiting_for_disconnect_ack {
            let mut serial_data = serial_data.lock().unwrap();
            if serial_data.ack_joystick_disconnect {
                // Ack received, stop resending and reset flag
                waiting_for_disconnect_ack = false;
                serial_data.ack_joystick_disconnect = false;  // Reset for next time
                println!("Received ACK_JOYSTICK_DISCONNECT");
            } else if last_disconnect_resend_time.elapsed() >= disconnect_resend_interval {
                // Temporarily release the lock before sending
                drop(serial_data);
                
                // Resend the disconnect message
                let no_joystick_message = Message {
                    command: NO_JOYSTICK_CONNECTED,
                    value: 0,
                };
                let serialized = serialize_message(&no_joystick_message);
                println!("Re-sending No Joystick Connected message");
                serial.write_all(&serialized).unwrap();
                last_disconnect_resend_time = Instant::now();
            }
        }

        // Handle joystick input events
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

        // Send movement/lift commands every 10ms
        if joystick_was_connected && last_command_time.elapsed() >= command_interval {
            let mut state = shared_state.lock().unwrap();

            // Handle movement commands.
            if let Some(new_movement) = state.to_movement_message() {
                let mut serial_data = serial_data.lock().unwrap();
                let ack_received = serial_data.ack_neutral;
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
                    re_sending_fix = true;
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
                        println!("Re-sending Lift Neutral due to no ACK.");
                        let serialized = serialize_message(&new_lift);
                        serial.write_all(&serialized).unwrap();
                        last_resend_time_lift = Instant::now();
                        last_acknowledge_time = Instant::now();
                    }
                }
                // If it's a different lift command, send it normally
                else if state.last_lift_message.as_ref() != Some(&new_lift) {
                    serial_data.ack_lift_neutral = false; // Reset ack_lift_neutral when switching lift command
                    re_sending_fix = true;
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

        // ACK logic
        let mut serial_data = serial_data.lock().unwrap();
        if serial_data.acknowledgement {
            ack_has_been_sent = false;
            serial_data.acknowledgement = false;
        }

        // Send ACK if needed, and resend if timeout occurs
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
