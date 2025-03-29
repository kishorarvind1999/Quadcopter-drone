use eframe::egui;
use egui::{ProgressBar, Vec2, Layout, Align, Grid};

use crate::constants::*;
use crate::comms::Message;
use gilrs::Gilrs;
use serde::{Deserialize, Serialize};
use std::env::args;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use tudelft_serial_upload::serial2::SerialPort;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};

mod ui_and_keyboard;
mod joystick_controller;
// mod joystick;
mod constants;
mod comms;

// use crate::joystick::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::joystick_controller::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::comms::{serialize_message, send_mode_command};
use crate::ui_and_keyboard::{SerialData, MyApp, AppWindow, customize_style};


fn main() {
    // Get the file (if any) and port.
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // Initialize gilrs for joystick events.
    let gilrs = Arc::new(Mutex::new(gilrs::Gilrs::new().unwrap()));

    // Create shared states for joystick and serial data.
    let joystick_state = Arc::new(Mutex::new(JoystickState::default()));
    let serial_data = Arc::new(Mutex::new(SerialData::default()));
    
    // Spawn thread to read serial data.
    let serial_port = port.clone();
    let serial_data_clone = Arc::clone(&serial_data);
    thread::spawn(move || {
        read_serial_data(serial_port, serial_data_clone);
    });

    // Spawn thread for joystick events.
    let gilrs_clone = Arc::clone(&gilrs);
    let js_state_clone = Arc::clone(&joystick_state);
    let serial_data_clone2 = Arc::clone(&serial_data);
    let joystick_port = port.clone();
    thread::spawn(move || {
        let serial = SerialPort::open(joystick_port, 115200).unwrap();
        // Pass the serial_data Arc so the joystick thread can check for ACK flags.
        read_joystick_ui(gilrs_clone, serial, js_state_clone, serial_data_clone2);
    });

    // Create and run the UI application.
    let app = MyApp {
        joystick_state,
        serial_data,
        current_window: AppWindow::Safe,
        last_keyboard_message: None,
        last_keyboard_resend_time: std::time::Instant::now(),
        start_time: std::time::Instant::now(),
        pitch_error_history: Vec::new(),
        roll_error_history: Vec::new(),
        yaw_error_history: Vec::new(),
        low_battery_warning: false,
        low_battery_timer: Some(std::time::Instant::now()),
    };
    

    // Run the eframe application.
    let native_options = eframe::NativeOptions::default();
    eframe::run_native(
        "Drone UI",
        native_options,
        Box::new(|cc| {
            // Apply the custom style at startup.
            customize_style(&cc.egui_ctx);
            Ok(Box::new(app))
        }),
    )
    .unwrap();
}


/// Reads drone data from the serial port.
fn read_serial_data(port: PathBuf, serial_data: Arc<Mutex<SerialData>>) {
    let mut serial = SerialPort::open(port, 115200).unwrap();
    serial.set_read_timeout(Duration::from_secs(1)).unwrap();
    let mut buf = [0u8; 255];
    let mut message_buffer = Vec::new();
    loop {
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                // let data = String::from_utf8_lossy(&buf[..num]);
                // println!("Received Bytes: {:?}", &buf[..num]);
                message_buffer.extend_from_slice(&buf[..num]);
                if let Some(data) = comms::deserialize_message(&mut message_buffer) {
                    // println!("Received: {}", data);
                    if !data.contains("ACKNOW") {
                        println!("{}", data); // Debug output (excluding ACKNOWLEDGEMENT_RECEIVED)
                    }
                    let mut serial_data = serial_data.lock().unwrap();
                    for line in data.lines() {
                        if line.starts_with("DTT:") {
                            serial_data.dtt = Some(line.replace("DTT:", "").trim().to_string());
                        } else if line.starts_with("MTR:") {
                            let mtr_values: Vec<i32> = line
                                .replace("MTR:", "")
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            if mtr_values.len() == 4 {
                                serial_data.mtr =
                                    Some([mtr_values[0], mtr_values[1], mtr_values[2], mtr_values[3]]);
                            }
                        } else if line.starts_with("YPR") {
                            let ypr_values: Vec<f32> = line
                                .replace("YPR", "")
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            if ypr_values.len() == 3 {
                                serial_data.ypr =
                                    Some([ypr_values[0], ypr_values[1], ypr_values[2]]);
                            }
                        }
                        else if line.starts_with("Keyboard yprl values:") {
                            let content = line.trim_start_matches("Keyboard yprl values:").trim();
                            let parts: Vec<&str> = content.split(',').collect();
                            let mut yaw = 0.0;
                            let mut pitch = 0.0;
                            let mut roll = 0.0;
                            let mut lift = 0.0;
                            for part in parts {
                                let part = part.trim();
                                if part.starts_with("Y ") {
                                    yaw = part["Y ".len()..].trim().parse::<f32>().unwrap_or(0.0);
                                } else if part.starts_with("P ") {
                                    pitch = part["P ".len()..].trim().parse::<f32>().unwrap_or(0.0);
                                } else if part.starts_with("R ") {
                                    roll = part["R ".len()..].trim().parse::<f32>().unwrap_or(0.0);
                                } else if part.starts_with("L ") {
                                    lift = part["L ".len()..].trim().parse::<f32>().unwrap_or(0.0);
                                }
                            }
                            serial_data.keyboard_yprl = Some([yaw, pitch, roll, lift]);
                        }
                        else if line.starts_with("ACC") {
                            let acc_values: Vec<i32> = line
                                .replace("ACC", "")
                                .split_whitespace()
                                .filter_map(|s| s.parse().ok())
                                .collect();
                            if acc_values.len() == 3 {
                                serial_data.acc =
                                    Some([acc_values[0], acc_values[1], acc_values[2]]);
                            }
                        } else if line.starts_with("BAT") {
                            if let Ok(bat) = line.replace("BAT", "").trim().parse::<i32>() {
                                serial_data.bat = Some(bat);
                            }
                        } else if line.starts_with("BAR") {
                            if let Ok(bar) = line.replace("BAR", "").trim().parse::<i32>() {
                                serial_data.bar = Some(bar);
                            }
                        } else if line.starts_with("State:") {
                            serial_data.state =
                                Some(line.replace("State:", "").trim().to_string());
                        } else if line.starts_with("Yaw error:") {
                            if let Ok(yaw_error) =
                                line.replace("Yaw error:", "").trim().parse::<f32>()
                            {
                                serial_data.yaw_error = Some(yaw_error);
                            }
                        } else if line.starts_with("Pitch error:") {
                            if let Ok(pitch_error) =
                                line.replace("Pitch error:", "").trim().parse::<f32>()
                            {
                                serial_data.pitch_error = Some(pitch_error);
                            }
                        } else if line.starts_with("ACK_NEUTRAL") {
                            serial_data.ack_neutral = true;
                            println!("Received ACK_NEUTRAL");
                        } else if line.starts_with("ACK_EXIT") {
                            serial_data.ack_exit_joystick = true;
                            println!("Received ACK_EXIT");
                        } else if line.starts_with("ACKNOWLEDGEMENT_RECEIVED") {
                            serial_data.acknowledgement = true;
                            // println!("Received ACKNOWLEDGEMENT");
                        } else if line.starts_with("ACK_LIFT_NEUTRAL") {
                            serial_data.ack_lift_neutral = true;
                            println!("Received ACK_LIFT_NEUTRAL");
                        } else if line.starts_with("Roll error:") {
                            if let Ok(roll_error) =
                                line.replace("Roll error:", "").trim().parse::<f32>()
                            {
                                serial_data.roll_error = Some(roll_error);
                            }
                        } else if line.starts_with("YAW_PID") {
                            // Parse YAW PID values
                            for token in line.split_whitespace() {
                                if token.starts_with("kp=") {
                                    if let Ok(value) = token["kp=".len()..].parse::<f32>() {
                                        serial_data.pid_yaw_kp = Some(value);
                                    }
                                } else if token.starts_with("ki=") {
                                    if let Ok(value) = token["ki=".len()..].parse::<f32>() {
                                        serial_data.pid_yaw_ki = Some(value);
                                    }
                                } else if token.starts_with("kd=") {
                                    if let Ok(value) = token["kd=".len()..].parse::<f32>() {
                                        serial_data.pid_yaw_kd = Some(value);
                                    }
                                }
                            }
                        } else if line.starts_with("PITCH_ROLL_PID") {
                            // Parse PITCH/ROLL PID values
                            for token in line.split_whitespace() {
                                if token.starts_with("kp=") {
                                    if let Ok(value) = token["kp=".len()..].parse::<f32>() {
                                        serial_data.pid_pitch_roll_kp = Some(value);
                                    }
                                } else if token.starts_with("ki=") {
                                    if let Ok(value) = token["ki=".len()..].parse::<f32>() {
                                        serial_data.pid_pitch_roll_ki = Some(value);
                                    }
                                } else if token.starts_with("kd=") {
                                    if let Ok(value) = token["kd=".len()..].parse::<f32>() {
                                        serial_data.pid_pitch_roll_kd = Some(value);
                                    }
                                }
                            }
                        }                        
                    }
                }
            }
            Err(e) => eprintln!("Serial read error: {:?}", e),
            _ => {}
        }
    }
}
