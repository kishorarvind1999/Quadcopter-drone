use eframe::egui;
mod comms;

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

mod joystick_controller;
mod keyboard;
mod constants;

use crate::joystick_controller::{get_command_name, read_joystick_ui, JoystickState};
use crate::keyboard::{read_keyboard_ui, KeyboardState};
use crate::comms::{serialize_message, send_mode_command};

/// Our UI application
struct MyApp {
    joystick_state: Arc<Mutex<JoystickState>>,
    keyboard_state: Arc<Mutex<KeyboardState>>,
    serial_data: Arc<Mutex<SerialData>>,
}

#[derive(Default, Debug)]
struct SerialData {
    dtt: Option<String>,      // Delta time
    mtr: Option<[i32; 4]>,   // Motor speeds
    ypr: Option<[f32; 3]>,   // Yaw, Pitch, Roll
    acc: Option<[i32; 3]>,    // Accelerometer data
    bat: Option<i32>,         // Battery level
    bar: Option<i32>,         // Barometer data
    state: Option<String>,    // State (e.g., "Safe")
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let joystick = self.joystick_state.lock().unwrap();
        let keyboard = self.keyboard_state.lock().unwrap();
        let serial_data = self.serial_data.lock().unwrap();

        // Left panel for joystick state
        egui::SidePanel::left("joystick_panel").show(ctx, |ui| {
            ui.heading("🎮 Joystick State");
            ui.separator();

            ui.label("Buttons:");
            ui.label(format!("{:?}", joystick.buttons));

            ui.label("Axes:");
            ui.label(format!("{:?}", joystick.axes));

            ui.separator();

            let current_command_name = joystick
                .current_command
                .map(|cmd| get_command_name(cmd))
                .unwrap_or("None");
            ui.label(format!(" Current Command: {}", current_command_name));

            ui.label(format!(" Last Message: {:?}", joystick.last_message));
        });

        // Right panel for keyboard state
        egui::SidePanel::right("keyboard_panel").show(ctx, |ui| {
            ui.heading("⌨️ Keyboard State");
            ui.separator();

            ui.label("🔑 Pressed Keys:");
            ui.label(format!("{:?}", keyboard.keys));
        });

        // Central panel for mode transition buttons and serial data
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("🚦 Mode Transitions");
            ui.separator();

            // Mode transition buttons
            egui::Grid::new("mode_buttons_grid")
                .num_columns(2)
                .spacing([40.0, 10.0])
                .show(ui, |ui| {
                    if ui.button("🛠️ Manual Mode").clicked() {
                        send_mode_command(MANUAL_MODE);
                    }
                    if ui.button("🔧 Calibration Mode").clicked() {
                        send_mode_command(CALIBRATION_MODE);
                    }
                    ui.end_row();

                    if ui.button("🌀 Yaw-Controlled Mode").clicked() {
                        send_mode_command(YAW_CONTROLLED_MODE);
                    }
                    if ui.button("🚀 Full-Control Mode").clicked() {
                        send_mode_command(FULL_CONTROL_MODE);
                    }
                    ui.end_row();
                });

            ui.add_space(20.0);

            // Serial data display
            ui.heading("📡 Serial Data");
            ui.separator();

            if let Some(dtt) = &serial_data.dtt {
                ui.label(format!("🕒 Delta Time: {} ms", dtt));
            }
            if let Some(mtr) = &serial_data.mtr {
                ui.label("🚀 Motor Speeds:");
                ui.label(format!("M1: {}, M2: {}, M3: {}, M4: {}", mtr[0], mtr[1], mtr[2], mtr[3]));
            }
            if let Some(ypr) = &serial_data.ypr {
                ui.label("🧭 Yaw, Pitch, Roll:");
                ui.label(format!("Yaw: {:.2}, Pitch: {:.2}, Roll: {:.2}", ypr[0], ypr[1], ypr[2]));
            }
            if let Some(acc) = &serial_data.acc {
                ui.label("📈 Accelerometer:");
                ui.label(format!("X: {}, Y: {}, Z: {}", acc[0], acc[1], acc[2]));
            }
            if let Some(bat) = &serial_data.bat {
                ui.label("🔋 Battery Level:");
                ui.label(format!("{}%", bat));
            }
            if let Some(bar) = &serial_data.bar {
                ui.label("🌡️ Barometer:");
                ui.label(format!("{} Pa", bar));
            }
            if let Some(state) = &serial_data.state {
                ui.label("🛡️ State:");
                ui.label(state);
            }
        });

        ctx.request_repaint();
    }
}

fn main() {
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // Initialize gilrs for joystick events.
    let gilrs = Arc::new(Mutex::new(Gilrs::new().unwrap()));

    // Create shared state for joystick, keyboard, and serial data.
    let joystick_state = Arc::new(Mutex::new(joystick_controller::JoystickState::default()));
    let keyboard_state = Arc::new(Mutex::new(keyboard::KeyboardState::default()));
    let serial_data = Arc::new(Mutex::new(SerialData::default())); // New shared state for serial data

    // Spawn a thread to read serial data.
    let serial_port = port.clone();
    let serial_data_clone = Arc::clone(&serial_data);
    thread::spawn(move || {
        read_serial_data(serial_port, serial_data_clone);
    });

    // Spawn a thread for joystick events.
    let gilrs_clone = Arc::clone(&gilrs);
    let js_state_clone = Arc::clone(&joystick_state);
    let joystick_port = port.clone();
    thread::spawn(move || {
        let serial = SerialPort::open(joystick_port, 115200).unwrap();
        read_joystick_ui(gilrs_clone, serial, js_state_clone);
    });

    // Spawn a thread for keyboard events.
    let kb_state_clone = Arc::clone(&keyboard_state);
    let keyboard_port = port.clone();
    thread::spawn(move || {
        let serial = SerialPort::open(keyboard_port, 115200).unwrap();
        keyboard::read_keyboard_ui(serial, kb_state_clone);
    });

    // let ack_port = port.clone();
    // // // Spawn a thread to send acknowledge messages every 50 ms.
    // thread::spawn(move || {
    //     let serial = SerialPort::open(ack_port, 115200).unwrap();
    //     let acknowledge_message = Message {
    //         command: ACKNOWLEDGE_MESSAGE,
    //         value: 0,
    //     };
    //     let serialized = serialize_message(&acknowledge_message);
    //     serial.write_all(&serialized).unwrap();

    //     thread::sleep(Duration::from_millis(50));
    // });

    // Launch the UI.
      let app = MyApp {
        joystick_state,
        keyboard_state,
        serial_data, // Pass serial data to the UI
    };
    let native_options = eframe::NativeOptions::default();
    eframe::run_native(
        "Joystick and Keyboard State",
        native_options,
        Box::new(|cc| {
            customize_style(&cc.egui_ctx); // Apply custom style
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
    loop {
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                let data = String::from_utf8_lossy(&buf[..num]);
                println!("{}", data); // Print to console for debugging

                // Parse the data and update the shared state
                let mut serial_data = serial_data.lock().unwrap();
                for line in data.lines() {
                    if line.starts_with("DTT:") {
                        serial_data.dtt = Some(line.replace("DTT:", "").trim().to_string());
                    } else if line.starts_with("MTR:") {
                        let mtr_values: Vec<i32> = line.replace("MTR:", "")
                            .split_whitespace()
                            .filter_map(|s| s.parse().ok())
                            .collect();
                        if mtr_values.len() == 4 {
                            serial_data.mtr = Some([mtr_values[0], mtr_values[1], mtr_values[2], mtr_values[3]]);
                        }
                    } else if line.starts_with("YPR") {
                        let ypr_values: Vec<f32> = line.replace("YPR", "")
                            .split_whitespace()
                            .filter_map(|s| s.parse().ok())
                            .collect();
                        if ypr_values.len() == 3 {
                            serial_data.ypr = Some([ypr_values[0], ypr_values[1], ypr_values[2]]);
                        }
                    } else if line.starts_with("ACC") {
                        let acc_values: Vec<i32> = line.replace("ACC", "")
                            .split_whitespace()
                            .filter_map(|s| s.parse().ok())
                            .collect();
                        if acc_values.len() == 3 {
                            serial_data.acc = Some([acc_values[0], acc_values[1], acc_values[2]]);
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
                        serial_data.state = Some(line.replace("State:", "").trim().to_string());
                    }
                }
            }
            Err(e) => eprintln!("Serial read error: {:?}", e),
            _ => {}
        }
    }
}

/// Customize the UI style
fn customize_style(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();

    // Customize fonts
    style.text_styles.insert(
        egui::TextStyle::Heading,
        egui::FontId::new(24.0, egui::FontFamily::Proportional),
    );
    style.text_styles.insert(
        egui::TextStyle::Body,
        egui::FontId::new(16.0, egui::FontFamily::Proportional),
    );

    // Customize spacing
    style.spacing.item_spacing = egui::Vec2::new(10.0, 10.0);
    style.spacing.button_padding = egui::Vec2::new(10.0, 5.0);

    // Apply the custom style
    ctx.set_style(style);
}