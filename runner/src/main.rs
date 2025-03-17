use eframe::egui;
use egui::{ProgressBar, Vec2, Layout, Align};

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

// mod joystick;
mod joystick_controller;
mod keyboard;
mod constants;
mod comms;

// use crate::joystick::{get_command_name, read_joystick_ui, JoystickState};
use crate::joystick_controller::{get_command_name, read_joystick_ui, JoystickState};
use crate::keyboard::{read_keyboard_ui, KeyboardState};
use crate::comms::{serialize_message, send_mode_command};

/// Application window types.
#[derive(Debug, Clone, PartialEq)]
enum AppWindow {
    Safe,
    Manual,
    Calibration,
    YawControlled,
    FullControl,
}

impl AppWindow {
    fn as_str(&self) -> &str {
        match self {
            AppWindow::Safe => "Safe",
            AppWindow::Manual => "Manual",
            AppWindow::Calibration => "Calibration",
            AppWindow::YawControlled => "YawControl", // state string received is "YawControl"
            AppWindow::FullControl => "FullControl",
        }
    }
}

/// Shared serial data read from the drone.
#[derive(Default, Debug)]
struct SerialData {
    // Although we still parse DTT, we do not display it in the UI.
    dtt: Option<String>,    // Delta time
    mtr: Option<[i32; 4]>,    // Motor speeds (0 to 400)
    ypr: Option<[f32; 3]>,    // Yaw, Pitch, Roll
    acc: Option<[i32; 3]>,    // Accelerometer data
    bat: Option<i32>,         // Battery level (0 to 1250)
    bar: Option<i32>,         // Barometer data
    state: Option<String>,    // State string (e.g., "Safe", "YawControl", etc.)
    yaw_error: Option<f32>,   // Yaw error
    pitch_error: Option<f32>, // Pitch error
    roll_error: Option<f32>,  // Roll error
    pid_kp: Option<f32>,      // PID kp value
    pid_ki: Option<f32>,      // PID ki value
    pid_kd: Option<f32>,      // PID kd value
}

/// Our UI application.
struct MyApp {
    joystick_state: Arc<Mutex<JoystickState>>,
    serial_data: Arc<Mutex<SerialData>>,
    current_window: AppWindow,
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Handle keyboard input using the updated API.
        self.handle_keyboard_input(ctx);

        // Update current window based on the parsed serial "State:" value.
        {
            let serial_data = self.serial_data.lock().unwrap();
            if let Some(state_str) = &serial_data.state {
                self.current_window = match state_str.as_str() {
                    "Safe" => AppWindow::Safe,
                    "Manual" => AppWindow::Manual,
                    "Calibration" => AppWindow::Calibration,
                    "YawControl" => AppWindow::YawControlled,
                    "FullControl" => AppWindow::FullControl,
                    _ => self.current_window.clone(),
                };
            }
        }

        // Top panel with current state and joystick command with value.
        egui::TopBottomPanel::top("top_panel").show(ctx, |ui| {
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                // State Box with Bold Text
                ui.label(
                    egui::RichText::new(format!("🔹 Current State: {}", self.current_window.as_str()))
                        .strong(),
                );

                let joystick = self.joystick_state.lock().unwrap();
                let j_info = if let Some(ref msg) = joystick.last_message {
                    format!("{} ({})", get_command_name(msg.command), msg.value)
                } else {
                    "Neutral (0)".to_string()
                };

                // Display the command with its value.
                ui.label(format!("🎮 Joystick Command: {}", j_info));
            });
        });

        // Swap between windows.
        match self.current_window {
            AppWindow::Safe => self.show_safe_window(ctx),
            _ => self.show_other_window(ctx),
        }
        ctx.request_repaint();
    }
}

impl MyApp {
    /// Handle keyboard input from the UI.
    fn handle_keyboard_input(&mut self, ctx: &egui::Context) {
        // Use a closure to obtain the current input state.
        let input = ctx.input(|state| state.clone());
        // Process key events.
        for event in &input.events {
            if let egui::Event::Key {
                key,
                pressed,
                modifiers: _,
                physical_key: _,
                repeat: _,
            } = event
            {
                if *pressed {
                    let command = match key {
                        egui::Key::Escape | egui::Key::Space => Some(KB_PANIC_MODE),
                        egui::Key::Num0 => Some(KB_SAFE_MODE),
                        egui::Key::Num1 => Some(KB_PANIC_MODE),
                        egui::Key::A => Some(KB_TRIM_THROTTLE_UP),
                        egui::Key::Z => Some(KB_TRIM_THROTTLE_DOWN),
                        egui::Key::ArrowLeft => Some(KB_TRIM_ROLL_LEFT),
                        egui::Key::ArrowRight => Some(KB_TRIM_ROLL_RIGHT),
                        egui::Key::ArrowUp => Some(KB_TRIM_PITCH_UP),
                        egui::Key::ArrowDown => Some(KB_TRIM_PITCH_DOWN),
                        egui::Key::Q => Some(KB_TRIM_YAW_LEFT),
                        egui::Key::W => Some(KB_TRIM_YAW_RIGHT),
                        egui::Key::U => Some(KB_TRIM_YAW_CONTROL_P_UP),
                        egui::Key::J => Some(KB_TRIM_YAW_CONTROL_P_DOWN),
                        egui::Key::I => Some(KB_TRIM_ROLL_PITCH_CONTROL_P_UP),
                        egui::Key::K => Some(KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN),
                        egui::Key::O => Some(KB_TRIM_ROLL_PITCH_CONTROL_D_UP),
                        egui::Key::L => Some(KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN),
                        egui::Key::M => Some(MANUAL_MODE),
                        _ => None,
                    };

                    if let Some(command) = command {
                        let value = match key {
                            egui::Key::A
                            | egui::Key::ArrowRight
                            | egui::Key::ArrowUp
                            | egui::Key::W => 75,
                            egui::Key::Z
                            | egui::Key::ArrowLeft
                            | egui::Key::ArrowDown
                            | egui::Key::Q => -75,
                            _ => 0,
                        };

                        let message = Message { command, value };
                        send_mode_command(command); // Send the command to the drone.
                        println!(
                            "Sending Command: {}, Value: {}",
                            get_command_name(command),
                            value
                        );
                    }
                }
            }
        }
    }

    /// Safe window: displays mode buttons and serial data.
    fn show_safe_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(10.0);
                ui.heading("🚦 Mode Transitions");
                ui.separator();

                // Centered mode buttons.
                ui.horizontal(|ui| {
                    if ui.button("🛠️ Manual Mode").clicked() {
                        send_mode_command(MANUAL_MODE);
                        println!("Sending Command: {} with value: 0", get_command_name(MANUAL_MODE));
                    }
                    if ui.button("🔧 Calibration Mode").clicked() {
                        send_mode_command(CALIBRATION_MODE);
                        println!("Sending Command: {} with value: 0", get_command_name(CALIBRATION_MODE));
                    }
                    if ui.button("🌀 Yaw-Controlled Mode").clicked() {
                        send_mode_command(YAW_CONTROLLED_MODE);
                        println!("Sending Command: {} with value: 0", get_command_name(YAW_CONTROLLED_MODE));
                    }
                    if ui.button("🚀 Full-Control Mode").clicked() {
                        send_mode_command(FULL_CONTROL_MODE);
                        println!("Sending Command: {} with value: 0", get_command_name(FULL_CONTROL_MODE));
                    }
                });

                ui.add_space(20.0);
                self.show_serial_data_section(ui);
            });
        });
    }

    /// Other windows: show a "Return to Safe" button, yaw control tuning (if applicable), and serial data.
    fn show_other_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                if ui.button("Return to Safe State").clicked() {
                    send_mode_command(EXIT);
                    println!("Sending Command: {} with value: 0", get_command_name(EXIT));
                }
                // Only show yaw tuning controls when in YawControlled or FullControl mode.
                if self.current_window == AppWindow::YawControlled || self.current_window == AppWindow::FullControl {
                    ui.separator();
                    ui.heading("⚙️ Control Tuning");
                    ui.horizontal(|ui| {
                        if ui.button("KP +").clicked() {
                            send_mode_command(KP_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KP_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KP -").clicked() {
                            send_mode_command(KP_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KP_CONST_MINUS),
                                -1
                            );
                        }
                        if ui.button("KI +").clicked() {
                            send_mode_command(KI_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KI_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KI -").clicked() {
                            send_mode_command(KI_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KI_CONST_MINUS),
                                -1
                            );
                        }
                        if ui.button("KD +").clicked() {
                            send_mode_command(KD_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KD_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KD -").clicked() {
                            send_mode_command(KD_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name(KD_CONST_MINUS),
                                -1
                            );
                        }
                    });
                }
                ui.add_space(20.0);
                self.show_serial_data_section(ui);
            });
        });
    }

    /// Serial data section with improved alignment and new features.
    fn show_serial_data_section(&self, ui: &mut egui::Ui) {
        ui.heading("📡 Serial Data");
        ui.separator();

        let serial_data = self.serial_data.lock().unwrap();

        // Do not display DTT in the UI.

        // Display Motor speeds.
        if let Some(mtr) = &serial_data.mtr {
            ui.label("🚀 Motor Speeds:");
            ui.columns(4, |cols| {
                for (i, col) in cols.iter_mut().enumerate() {
                    let speed = mtr[i];
                    let progress = (speed as f32 / 500.0).clamp(0.0, 1.0);
                    col.vertical_centered(|ui| {
                        ui.label(format!("M{}", i + 1));
                        ui.add(ProgressBar::new(progress).desired_width(80.0));
                        ui.label(format!("{}", speed));
                    });
                }
            });
        }

        // Display Yaw, Pitch, Roll.
        if let Some(ypr) = &serial_data.ypr {
            ui.vertical_centered(|ui| {
                ui.label("🧭 Yaw, Pitch, Roll:");
                ui.horizontal(|ui| {
                    ui.label(format!("Yaw: {:.5}", ypr[0]));
                    ui.label(format!("Pitch: {:.5}", ypr[1]));
                    ui.label(format!("Roll: {:.5}", ypr[2]));
                });
            });
        }

        // Display Accelerometer data.
        if let Some(acc) = &serial_data.acc {
            ui.vertical_centered(|ui| {
                ui.label("📈 Accelerometer:");
                ui.horizontal(|ui| {
                    ui.label(format!("X: {}", acc[0]));
                    ui.label(format!("Y: {}", acc[1]));
                    ui.label(format!("Z: {}", acc[2]));
                });
            });
        }

        // Display Battery level.
        if let Some(bat) = serial_data.bat {
            ui.vertical_centered(|ui| {
                ui.label("🔋 Battery Level:");
                let battery_progress = (bat as f32 / 1250.0).clamp(0.0, 1.0);
                ui.add(ProgressBar::new(battery_progress).desired_width(150.0));
                ui.label(format!("{}", bat));
            });
        }

        // Display Barometer reading.
        if let Some(bar) = serial_data.bar {
            ui.vertical_centered(|ui| {
                ui.label("🌡️ Barometer:");
                ui.label(format!("{} Pa", bar));
            });
        }

        // Extra data: errors and PID values in FullControl, Calibration or YawControl modes.
        if let Some(state) = &serial_data.state {
            if state == "FullControl" || state == "Calibration" || state == "YawControl" {
                if let Some(yaw_error) = serial_data.yaw_error {
                    ui.vertical_centered(|ui| {
                        ui.label("🔄 Yaw Error:");
                        ui.label(format!("{:.5}", yaw_error));
                    });
                }
                if let Some(pitch_error) = serial_data.pitch_error {
                    ui.vertical_centered(|ui| {
                        ui.label("🔄 Pitch Error:");
                        ui.label(format!("{:.5}", pitch_error));
                    });
                }
                if let Some(roll_error) = serial_data.roll_error {
                    ui.vertical_centered(|ui| {
                        ui.label("🔄 Roll Error:");
                        ui.label(format!("{:.5}", roll_error));
                    });
                }
                // Display PID constants for YawControl and FullControl modes.
                if state == "YawControl" || state == "FullControl" {
                    if let (Some(kp), Some(ki), Some(kd)) = (serial_data.pid_kp, serial_data.pid_ki, serial_data.pid_kd) {
                        ui.vertical_centered(|ui| {
                            ui.label("🛠️ PID Constants:");
                            ui.label(format!("kp: {:.5}, ki: {:.5}, kd: {:.5}", kp, ki, kd));
                        });
                    }
                }
            }
        }
    }
}

fn main() {
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // Initialize gilrs for joystick events.
    let gilrs = Arc::new(Mutex::new(Gilrs::new().unwrap()));

    // Create shared state for joystick and serial data.
    let joystick_state = Arc::new(Mutex::new(JoystickState::default()));
    let serial_data = Arc::new(Mutex::new(SerialData::default()));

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

    // Launch the UI.
    let app = MyApp {
        joystick_state,
        serial_data,
        current_window: AppWindow::Safe,
    };
    let native_options = eframe::NativeOptions::default();
    eframe::run_native(
        "Drone UI",
        native_options,
        Box::new(|cc| {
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
    loop {
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                let data = String::from_utf8_lossy(&buf[..num]);
                println!("{}", data); // Debug output.

                // Parse the data and update the shared state.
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
                            serial_data.mtr = Some([
                                mtr_values[0],
                                mtr_values[1],
                                mtr_values[2],
                                mtr_values[3],
                            ]);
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
                    } else if line.starts_with("Yaw error:") {
                        if let Ok(yaw_error) = line.replace("Yaw error:", "").trim().parse::<f32>() {
                            serial_data.yaw_error = Some(yaw_error);
                        }
                    } else if line.starts_with("Pitch error:") {
                        if let Ok(pitch_error) = line.replace("Pitch error:", "").trim().parse::<f32>() {
                            serial_data.pitch_error = Some(pitch_error);
                        }
                    } else if line.starts_with("Roll error:") {
                        if let Ok(roll_error) = line.replace("Roll error:", "").trim().parse::<f32>() {
                            serial_data.roll_error = Some(roll_error);
                        }
                    } else if line.contains("kp:") {
                        // Parse PID constants from a line that may contain kp, ki, kd.
                        for token in line.split_whitespace() {
                            if token.starts_with("kp:") {
                                if let Ok(value) = token["kp:".len()..].trim().parse::<f32>() {
                                    serial_data.pid_kp = Some(value);
                                }
                            } else if token.starts_with("ki:") {
                                if let Ok(value) = token["ki:".len()..].trim().parse::<f32>() {
                                    serial_data.pid_ki = Some(value);
                                }
                            } else if token.starts_with("kd:") {
                                if let Ok(value) = token["kd:".len()..].trim().parse::<f32>() {
                                    serial_data.pid_kd = Some(value);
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

/// Customize the UI style.
fn customize_style(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.text_styles.insert(
        egui::TextStyle::Heading,
        egui::FontId::new(24.0, egui::FontFamily::Proportional),
    );
    style.text_styles.insert(
        egui::TextStyle::Body,
        egui::FontId::new(16.0, egui::FontFamily::Proportional),
    );
    style.spacing.item_spacing = Vec2::new(10.0, 10.0);
    style.spacing.button_padding = Vec2::new(10.0, 5.0);
    ctx.set_style(style);
}
