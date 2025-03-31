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

mod joystick_controller;
// mod joystick;
mod keyboard;
mod constants;
// mod flash_logs;
mod comms;

// use crate::joystick::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::joystick_controller::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::keyboard::{read_keyboard_ui, KeyboardState, get_command_name_keyboard};
use crate::comms::{serialize_message, send_mode_command};

/// Returns a human-readable name for non-joystick commands.
pub(crate) fn get_command_name_rest(command: i16) -> &'static str {
    match command {
        MANUAL_MODE => "MANUAL_MODE",
        CALIBRATION_MODE => "CALIBRATION_MODE",
        YAW_CONTROLLED_MODE => "YAW_CONTROLLED_MODE",
        FULL_CONTROL_MODE => "FULL_CONTROL_MODE",
        RAW_SENSING_MODE => "RAW_SENSING_MODE",
        READ_LOGS => "READ_LOGS",
        KP_CONST_PLUS => "KP_CONST_PLUS",
        KP_CONST_MINUS => "KP_CONST_MINUS",
        KI_CONST_PLUS => "KI_CONST_PLUS",
        KI_CONST_MINUS => "KI_CONST_MINUS",
        KD_CONST_PLUS => "KD_CONST_PLUS",
        KD_CONST_MINUS => "KD_CONST_MINUS",
        KB_PANIC_MODE => "KB_PANIC_MODE",
        KB_SAFE_MODE => "KB_SAFE_MODE",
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
        EXIT => "EXIT",
        NEUTRAL => "NEUTRAL",
        _ => "UNKNOWN",
    }
}

/// Application window types.
#[derive(Debug, Clone, PartialEq)]
enum AppWindow {
    Safe,
    Panic,
    Manual,
    Calibration,
    YawControlled,
    FullControl,
    RawSensing,
    ReadLogs,
}


impl AppWindow {
    fn as_str(&self) -> &str {
        match self {
            AppWindow::Safe => "Safe",
            AppWindow::Panic => "Panic",
            AppWindow::Manual => "Manual",
            AppWindow::Calibration => "Calibration",
            AppWindow::YawControlled => "YawControl",
            AppWindow::FullControl => "FullControl",
            AppWindow::RawSensing => "RawSensing",
            AppWindow::ReadLogs => "ReadLogs",


        }
    }
}

/// Shared serial data read from the drone.
#[derive(Default, Debug)]
struct SerialData {
    dtt: Option<String>,
    mtr: Option<[i32; 4]>,
    ypr: Option<[f32; 3]>, // yaw, pitch, roll (from embedded data)
    acc: Option<[i32; 3]>,
    bat: Option<i32>,
    bar: Option<i32>,
    state: Option<String>, // e.g. "Safe", "Manual", etc.
    yaw_error: Option<f32>,
    pitch_error: Option<f32>,
    roll_error: Option<f32>,
    pid_kp: Option<f32>,
    pid_ki: Option<f32>,
    pid_kd: Option<f32>,
    keyboard_yprl: Option<[f32; 4]>,
    // New flags for acknowledgments.
    pub ack_neutral: bool,
    pub ack_lift_neutral: bool,
    pub ack_exit_joystick: bool,
    pub acknowledgement: bool,
}


/// Our UI application.
struct MyApp {
    joystick_state: Arc<Mutex<JoystickState>>,
    serial_data: Arc<Mutex<SerialData>>,
    current_window: AppWindow,
    last_keyboard_message: Option<Message>,
    last_keyboard_resend_time: std::time::Instant,
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.handle_keyboard_input(ctx);

        // Update current window based on the parsed serial state.
        {
            let serial_data = self.serial_data.lock().unwrap();
            if let Some(state_str) = &serial_data.state {
                self.current_window = match state_str.as_str() {
                    "Safe" => AppWindow::Safe,
                    "Panic" => AppWindow::Panic,          // <-- Map "Panic" state to Panic window
                    "Manual" => AppWindow::Manual,
                    "Calibration" => AppWindow::Calibration,
                    "YawControl" => AppWindow::YawControlled,
                    "FullControl" => AppWindow::FullControl,
                    "RawSensing" => AppWindow::RawSensing,

                    _ => self.current_window.clone(),
                };
            }
        }

        // Re-send the keyboard panic command only if the current state is NOT Panic.
        const CRITICAL_RESEND_INTERVAL: std::time::Duration = std::time::Duration::from_millis(40);
        if let Some(msg) = &self.last_keyboard_message {
            if msg.command == KB_PANIC_MODE {
                if self.current_window != AppWindow::Panic
                    && self.last_keyboard_resend_time.elapsed() >= CRITICAL_RESEND_INTERVAL
                {
                    // We haven't received the Panic state yet, so re-send the KB_PANIC_MODE command.
                    send_mode_command(KB_PANIC_MODE);
                    println!("Re-sending keyboard panic command because state is not yet Panic");
                    self.last_keyboard_resend_time = std::time::Instant::now();
                } else if self.current_window == AppWindow::Panic {
                    // Once the state becomes Panic, stop re-sending.
                    self.last_keyboard_message = None;
                }
            }
        }


        // Top panel shows the current state and joystick input for both movement and lift.
        egui::TopBottomPanel::top("top_panel").show(ctx, |ui| {
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                ui.label(
                    egui::RichText::new(format!("🔹 Current State: {}", self.current_window.as_str()))
                        .strong(),
                );
                let joystick = self.joystick_state.lock().unwrap();
                let movement_info = if let Some(ref msg) = joystick.last_movement_message {
                    format!("{} ({})", get_command_name_joystick(msg.command), msg.value)
                } else {
                    "Neutral (0)".to_string()
                };
                let lift_info = if let Some(ref msg) = joystick.last_lift_message {
                    format!("{} ({})", get_command_name_joystick(msg.command), msg.value)
                } else {
                    "Neutral (0)".to_string()
                };
                ui.label(format!("🎮 Movement Command: {}", movement_info));
                ui.label(format!("🎮 Lift Command: {}", lift_info));
            });
        });


        // Display the appropriate window.
        match self.current_window {
            AppWindow::Safe => self.show_safe_window(ctx),
            AppWindow::Panic => self.show_panic_window(ctx),  // <-- Show Panic UI
            _ => self.show_other_window(ctx),
        }
        ctx.request_repaint();
    }
}

impl MyApp {
    /// Handle keyboard input events.
    fn handle_keyboard_input(&mut self, ctx: &egui::Context) {
        let input = ctx.input(|state| state.clone());
        for event in &input.events {
            if let egui::Event::Key { key, pressed, .. } = event {
                if *pressed {
                    let command = match key {
                        // New mappings for numeric keys:
                        egui::Key::Num0 => Some(KB_SAFE_MODE),         // 0 = Safe mode
                        egui::Key::Num1 => Some(KB_PANIC_MODE),         // 1 = Panic mode
                        egui::Key::Num2 => Some(MANUAL_MODE),           // 2 = Manual mode
                        egui::Key::Num3 => Some(CALIBRATION_MODE),      // 3 = Calibration mode
                        egui::Key::Num4 => Some(YAW_CONTROLLED_MODE),     // 4 = Yaw-control mode
                        egui::Key::Num5 => Some(FULL_CONTROL_MODE),       // 5 = Full-control mode
                        egui::Key::Num6 => Some(RAW_SENSING_MODE),       // 6 = RawSensing mode

                        egui::Key::Escape | egui::Key::Space => Some(KB_PANIC_MODE),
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
                        // For mode commands, value 0 is used.
                        let value = match key {
                            egui::Key::A | egui::Key::ArrowRight | egui::Key::ArrowUp | egui::Key::W => 5,
                            egui::Key::Z | egui::Key::ArrowLeft | egui::Key::ArrowDown | egui::Key::Q => -5,
                            _ => 0,
                        };

                        let message = Message { command, value };
                        let serialized = serialize_message(&message);
                        println!("Sending bytes to drone: {:?}\n", serialized);
                        let mut serial: SerialPort =
                            SerialPort::open(PathBuf::from("/dev/ttyUSB0"), 115200).unwrap();
                        serial.write_all(&serialized).unwrap();
                        println!(
                            "Sending Command: {}, Value: {}",
                            get_command_name_keyboard(command),
                            value
                        );

                        // If this is the panic command, save it for re-sending.
                        if command == KB_PANIC_MODE {
                            self.last_keyboard_message = Some(message);
                            self.last_keyboard_resend_time = std::time::Instant::now();
                        }
                    }
                }
            }
        }
    }

    /// The Safe window shows mode buttons and serial data.
    fn show_safe_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(10.0);
                ui.heading("🚦 Mode Transitions");
                ui.separator();

                ui.horizontal(|ui| {
                    if ui.button("🛠️ Manual Mode").clicked() {
                        send_mode_command(MANUAL_MODE);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(MANUAL_MODE)
                        );
                    }
                    if ui.button("🔧 Calibration Mode").clicked() {
                        send_mode_command(CALIBRATION_MODE);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(CALIBRATION_MODE)
                        );
                    }
                    if ui.button("🌀 Yaw-Controlled Mode").clicked() {
                        send_mode_command(YAW_CONTROLLED_MODE);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(YAW_CONTROLLED_MODE)
                        );
                    }


                    if ui.button("🚀 Full-Control Mode").clicked() {
                        send_mode_command(FULL_CONTROL_MODE);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(FULL_CONTROL_MODE)
                        );
                    }

                    if ui.button("📟 Raw Sensing Mode").clicked() {
                        send_mode_command(RAW_SENSING_MODE);
                        self.current_window = AppWindow::RawSensing;
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(RAW_SENSING_MODE)
                        );
                    }

                    // New Panic Mode button:
                    if ui.button("⚠️ Panic Mode").clicked() {
                        send_mode_command(KB_PANIC_MODE);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(KB_PANIC_MODE)
                        );
                    }
                    if ui.button("Read Logs").clicked() {
                        send_mode_command(READ_LOGS);
                        println!(
                            "Sending Command: {} with value: 0",
                            get_command_name_rest(READ_LOGS),
                            1
                        );
                    }
                });

                ui.add_space(20.0);
                self.show_serial_data_section(ui);
            });
        });
    }

    /// For modes other than Safe, show a "Return to Safe" button, tuning controls (if applicable) and serial data.
    fn show_other_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                if ui.button("Return to Safe State").clicked() {
                    send_mode_command(EXIT);
                    println!(
                        "Sending Command: {} with value: 0",
                        get_command_name_rest(EXIT)
                    );
                }
                if self.current_window == AppWindow::YawControlled
                    || self.current_window == AppWindow::RawSensing 
                    || self.current_window == AppWindow::FullControl 
                    {
                    ui.separator();
                    ui.heading("⚙️ Control Tuning");
                    ui.horizontal(|ui| {
                        if ui.button("KP +").clicked() {
                            send_mode_command(KP_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KP_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KP -").clicked() {
                            send_mode_command(KP_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KP_CONST_MINUS),
                                -1
                            );
                        }
                        if ui.button("KI +").clicked() {
                            send_mode_command(KI_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KI_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KI -").clicked() {
                            send_mode_command(KI_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KI_CONST_MINUS),
                                -1
                            );
                        }
                        if ui.button("KD +").clicked() {
                            send_mode_command(KD_CONST_PLUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KD_CONST_PLUS),
                                1
                            );
                        }
                        if ui.button("KD -").clicked() {
                            send_mode_command(KD_CONST_MINUS);
                            println!(
                                "Sending Command: {} with value: {}",
                                get_command_name_rest(KD_CONST_MINUS),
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

    /// The Panic mode window with a warning, motor valus, and an option to return to Safe mode.
    fn show_panic_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                // Panic warning heading.
                ui.heading(egui::RichText::new("🚨 PANIC MODE").color(egui::Color32::RED));
                ui.separator();
                ui.label("The drone is in PANIC mode. Immediate action may be required.");
                ui.add_space(20.0);
                
                // Show motor values and other serial data.
                self.show_serial_data_section(ui);
                ui.add_space(20.0);
                
                // Button to return to Safe mode.
                if ui.button("Return to Safe State").clicked() {
                    send_mode_command(EXIT);
                    println!("Sending Command: {} with value: 0", get_command_name_rest(EXIT));
                }
            });
        });
    }


    /// Display serial data in various blocks.
    fn show_serial_data_section(&self, ui: &mut egui::Ui) {
        ui.heading("📡 Serial Data");
        ui.separator();
    
        let serial_data = self.serial_data.lock().unwrap();
    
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
    
        if let Some(bat) = serial_data.bat {
            ui.vertical_centered(|ui| {
                ui.label("🔋 Battery Level:");
                let battery_progress = (bat as f32 / 1250.0).clamp(0.0, 1.0);
                ui.add(ProgressBar::new(battery_progress).desired_width(150.0));
                ui.label(format!("{}", bat));
            });
        }
    
        if let Some(bar) = serial_data.bar {
            ui.vertical_centered(|ui| {
                ui.label("🌡️ Barometer:");
                ui.label(format!("{} Pa", bar));
            });
        }
    
        if let Some(state) = &serial_data.state {
            if state == "FullControl" || state == "Calibration" || state == "YawControl" || state == "RawSensing" {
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
                if state == "YawControl" || state == "FullControl" || state == "RawSensing"  {
                    if let (Some(kp), Some(ki), Some(kd)) =
                        (serial_data.pid_kp, serial_data.pid_ki, serial_data.pid_kd)
                    {
                        ui.vertical_centered(|ui| {
                            ui.label("🛠️ PID Constants:");
                            ui.label(format!("kp: {:.5}, ki: {:.5}, kd: {:.5}", kp, ki, kd));
                        });
                    }
                }
            }
        }
            // Only in Manual mode, display the keyboard YPRL values.
        if self.current_window == AppWindow::Manual {
            if let Some(kb) = &serial_data.keyboard_yprl {
                ui.add_space(20.0);
                ui.heading("Keyboard Values");
                ui.separator();
                
                // Match the layout and spacing of the motor values
                Grid::new("keyboard_values_grid").num_columns(4).striped(true).show(ui, |ui| {
                    let labels = ["Yaw", "Pitch", "Roll", "Lift"];
                    
                    ui.spacing_mut().item_spacing.x = 10.0;
                    for (i, &label) in labels.iter().enumerate() {
                        ui.label(label);
                        let progress = (kb[i] / 500.0).clamp(0.0, 1.0);
                        ui.add(ProgressBar::new(progress).desired_width(80.0));
                        ui.label(format!("{:.0}", kb[i]));
                        ui.end_row();
                    }
                });
            }
        }
    }
}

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
    };
    let native_options = eframe::NativeOptions::default();
    eframe::run_native(
        "Drone UI",
        native_options,
        Box::new(|cc| {
            // Customize the egui style if desired.
            // customize_style(&cc.egui_ctx);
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
                    } else if line.contains("kp:") {
                        for token in line.split_whitespace() {
                            if token.starts_with("kp:") {
                                if let Ok(value) =
                                    token["kp:".len()..].trim().parse::<f32>()
                                {
                                    serial_data.pid_kp = Some(value);
                                }
                            } else if token.starts_with("ki:") {
                                if let Ok(value) =
                                    token["ki:".len()..].trim().parse::<f32>()
                                {
                                    serial_data.pid_ki = Some(value);
                                }
                            } else if token.starts_with("kd:") {
                                if let Ok(value) =
                                    token["kd:".len()..].trim().parse::<f32>()
                                {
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
