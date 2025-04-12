use crate::constants::*;
use eframe::egui;
use egui::{Align, CollapsingHeader, Color32, Frame, Grid, Layout, ProgressBar, Stroke, Vec2};
use egui_plot::{Line, Plot, PlotPoints};

use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use tudelft_serial_upload::serial2::SerialPort;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};

use crate::comms::{send_mode_command, serialize_message, Message};
use crate::joystick::{get_command_name_joystick, read_joystick_ui, JoystickState};
// use crate::joystick_controller::{get_command_name_joystick, read_joystick_ui, JoystickState};

// Plot configuration constants
const MAX_HISTORY: usize = 1000; // Max data points to store in history
const Y_AXIS_MIN: f64 = -2.0; // Min Y value for pitch/roll plots
const Y_AXIS_MAX: f64 = 2.0; // Max Y value for pitch/roll plots
const YAW_AXIS_MIN: f64 = -100.0; // Min Y value for yaw plot
const YAW_AXIS_MAX: f64 = 100.0; // Max Y value for yaw plot

/// Returns a readable name for non-joystick commands.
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

/// Represents the different application windows/states
#[derive(Debug, Clone, PartialEq)]
pub enum AppWindow {
    Safe,
    Panic,
    Manual,
    Calibration,
    YawControlled,
    FullControl,
    HeightControl,
    RawSensing,
    ReadLogs,
}

impl AppWindow {
    /// Returns the string representation of the window state
    fn as_str(&self) -> &str {
        match self {
            AppWindow::Safe => "Safe",
            AppWindow::Panic => "Panic",
            AppWindow::Manual => "Manual",
            AppWindow::Calibration => "Calibration",
            AppWindow::YawControlled => "YawControl",
            AppWindow::FullControl => "FullControl",
            AppWindow::HeightControl => "HeightControl",
            AppWindow::RawSensing => "RawSensing",
            AppWindow::ReadLogs => "ReadLogs",
        }
    }
}

/// Shared serial data read from the drone.
#[derive(Default, Debug)]
pub struct SerialData {
    pub dtt: Option<String>,
    pub mtr: Option<[i32; 4]>,
    pub ypr: Option<[f32; 3]>,
    pub acc: Option<[i32; 3]>,
    pub bat: Option<i32>,
    pub bar: Option<i32>,
    pub state: Option<String>,
    pub yaw_error: Option<f32>,
    pub pitch_error: Option<f32>,
    pub roll_error: Option<f32>,
    pub pid_yaw_kp: Option<f32>,
    pub pid_yaw_ki: Option<f32>,
    pub pid_yaw_kd: Option<f32>,
    pub pid_pitch_roll_kp: Option<f32>,
    pub pid_pitch_roll_ki: Option<f32>,
    pub pid_pitch_roll_kd: Option<f32>,
    pub keyboard_yprl: Option<[f32; 4]>,
    pub ack_neutral: bool,
    pub ack_lift_neutral: bool,
    pub ack_exit_joystick: bool,
    pub ack_joystick_disconnect: bool,
    pub acknowledgement: bool,
    pub joystick_not_neutral_message: bool,
    pub joystick_not_neutral_timer: Option<std::time::Instant>,
}

/// Our UI application.
pub struct MyApp {
    pub joystick_state: Arc<Mutex<JoystickState>>,
    pub serial_data: Arc<Mutex<SerialData>>,
    pub current_window: AppWindow,
    pub last_keyboard_message: Option<Message>,
    pub last_keyboard_resend_time: std::time::Instant,
    pub start_time: std::time::Instant,
    pub pitch_error_history: Vec<[f64; 2]>,
    pub roll_error_history: Vec<[f64; 2]>,
    pub yaw_error_history: Vec<[f64; 2]>,
    pub barometer_history: Vec<[f64; 2]>,
    pub low_battery_warning: bool,
    pub low_battery_timer: Option<std::time::Instant>,
    pub joystick_calibrated: bool,
    pub show_calibration_message: bool,
    pub calibration_required_message: bool,
    pub calibration_required_timer: Option<std::time::Instant>,
    pub has_visited_calibration: bool,
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        // Apply custom UI styling
        customize_style(ctx);

        // Handle keyboard input
        self.handle_keyboard_input(ctx);

        // Update the current window based on the serial data state
        {
            let serial_data = self.serial_data.lock().unwrap();
            if let Some(state_str) = &serial_data.state {
                self.current_window = match state_str.as_str() {
                    "Safe" => AppWindow::Safe,
                    "Panic" => AppWindow::Panic,
                    "Manual" => AppWindow::Manual,
                    "Calibration" => {
                        self.has_visited_calibration = true;
                        AppWindow::Calibration
                    }
                    "YawControl" => AppWindow::YawControlled,
                    "FullControl" => AppWindow::FullControl,
                    "HeightControl" => AppWindow::HeightControl,
                    "RawSensing" => AppWindow::RawSensing,
                    "ReadLogs" => AppWindow::ReadLogs,

                    _ => self.current_window.clone(),
                };
            }
        }

        // Check joystick calibration status
        {
            let joystick = self.joystick_state.lock().unwrap();
            self.joystick_calibrated = joystick.current_lift_command == Some(LIFT_NEUTRAL)
                && joystick.current_movement_command == Some(NEUTRAL);

            if self.joystick_calibrated {
                self.show_calibration_message = false;
            }
        }

        // Re-send the keyboard panic command if necessary.
        const CRITICAL_RESEND_INTERVAL: std::time::Duration = std::time::Duration::from_millis(40);
        if let Some(msg) = &self.last_keyboard_message {
            if msg.command == KB_PANIC_MODE {
                if self.current_window != AppWindow::Panic
                    && self.last_keyboard_resend_time.elapsed() >= CRITICAL_RESEND_INTERVAL
                {
                    send_mode_command(KB_PANIC_MODE);
                    println!("Re-sending keyboard panic command because state is not yet Panic");
                    self.last_keyboard_resend_time = std::time::Instant::now();
                } else if self.current_window == AppWindow::Panic {
                    self.last_keyboard_message = None;
                }
            }
        }

        // Update history for plots
        if self.current_window == AppWindow::YawControlled
            || self.current_window == AppWindow::FullControl
            || self.current_window == AppWindow::HeightControl
            || self.current_window == AppWindow::RawSensing
        {
            let elapsed = self.start_time.elapsed().as_secs_f64();
            let serial_data = self.serial_data.lock().unwrap();

            // Add new points to history buffers
            if let Some(pitch_error) = serial_data.pitch_error {
                self.pitch_error_history.push([elapsed, pitch_error as f64]);
            }
            if let Some(roll_error) = serial_data.roll_error {
                self.roll_error_history.push([elapsed, roll_error as f64]);
            }
            if let Some(yaw_error) = serial_data.yaw_error {
                self.yaw_error_history.push([elapsed, yaw_error as f64]);
            }
            if let Some(bar) = serial_data.bar {
                self.barometer_history.push([elapsed, bar as f64]);
            }

            // Trim history to max length
            if self.pitch_error_history.len() > MAX_HISTORY {
                self.pitch_error_history
                    .drain(0..(self.pitch_error_history.len() - MAX_HISTORY));
            }
            if self.roll_error_history.len() > MAX_HISTORY {
                self.roll_error_history
                    .drain(0..(self.roll_error_history.len() - MAX_HISTORY));
            }
            if self.yaw_error_history.len() > MAX_HISTORY {
                self.yaw_error_history
                    .drain(0..(self.yaw_error_history.len() - MAX_HISTORY));
            }
            if self.barometer_history.len() > MAX_HISTORY {
                self.barometer_history
                    .drain(0..(self.barometer_history.len() - MAX_HISTORY));
            }
        }

        // Battery monitoring logic
        {
            let serial_data = self.serial_data.lock().unwrap();
            if let Some(bat) = serial_data.bat {
                if bat <= 1100 && bat >= 400 {
                    if self.low_battery_timer.is_none() {
                        self.low_battery_timer = Some(std::time::Instant::now());
                    }
                    self.low_battery_warning = true;
                } else {
                    // Reset if battery recovers or if timer expired
                    if self.low_battery_timer.map_or(false, |t| {
                        t.elapsed() > std::time::Duration::from_millis(200)
                    }) {
                        self.low_battery_warning = false;
                        self.low_battery_timer = None;
                    }
                }
            }
        }

        // Render top panel with current state
        egui::TopBottomPanel::top("state_panel").show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(10.0);
                ui.heading(
                    egui::RichText::new(format!(
                        "🔹 Current State: {}",
                        self.current_window.as_str()
                    ))
                    .size(32.0)
                    .strong(),
                );
                ui.add_space(10.0);
            });
        });

        // Render bottom panel with joystick status
        egui::TopBottomPanel::bottom("joystick_panel").show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                let joystick = self.joystick_state.lock().unwrap();
                let movement_info = if let Some(ref msg) = joystick.last_movement_message {
                    format!(
                        "Movement: {} ({})",
                        get_command_name_joystick(msg.command),
                        msg.value
                    )
                } else {
                    "Movement: Neutral (0)".to_string()
                };
                let lift_info = if let Some(ref msg) = joystick.last_lift_message {
                    format!(
                        "Lift: {} ({})",
                        get_command_name_joystick(msg.command),
                        msg.value
                    )
                } else {
                    "Lift: Neutral (0)".to_string()
                };
                ui.add_space(10.0);
                ui.label(
                    egui::RichText::new(format!("🎮 {}   |   {}", movement_info, lift_info))
                        .size(24.0)
                        .color(egui::Color32::LIGHT_BLUE),
                );
                ui.add_space(10.0);
            });
        });

        // Display the appropriate window (which uses a CentralPanel).
        match self.current_window {
            AppWindow::Safe => self.show_safe_window(ctx),
            AppWindow::Panic => self.show_panic_window(ctx),
            _ => self.show_other_window(ctx),
        }

        ctx.request_repaint();
    }
}

impl MyApp {
    /// Handles keyboard input and sends corresponding commands
    fn handle_keyboard_input(&mut self, ctx: &egui::Context) {
        let input = ctx.input(|state| state.clone());
        for event in &input.events {
            if let egui::Event::Key { key, pressed, .. } = event {
                if *pressed {
                    let command = match key {
                        // Mode selection keys
                        egui::Key::Num0 => Some(KB_SAFE_MODE),
                        egui::Key::Num1 => Some(KB_PANIC_MODE),
                        egui::Key::Num2 => Some(MANUAL_MODE),
                        egui::Key::Num3 => Some(CALIBRATION_MODE),
                        egui::Key::Num4 => Some(YAW_CONTROLLED_MODE),
                        egui::Key::Num5 => Some(FULL_CONTROL_MODE),
                        egui::Key::Num6 => Some(RAW_SENSING_MODE),
                        egui::Key::Num7 => Some(HEIGHT_CONTROL_MODE),

                        // Other necessary keys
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
                        // For trim commands, use ±5 value, otherwise 0
                        let value = match key {
                            egui::Key::A
                            | egui::Key::ArrowRight
                            | egui::Key::ArrowUp
                            | egui::Key::W => 5,
                            egui::Key::Z
                            | egui::Key::ArrowLeft
                            | egui::Key::ArrowDown
                            | egui::Key::Q => -5,
                            _ => 0,
                        };

                        // Check if calibration is required for certain modes
                        let needs_calibration = matches!(
                            command,
                            FULL_CONTROL_MODE | YAW_CONTROLLED_MODE | RAW_SENSING_MODE
                        );

                        if needs_calibration && !self.has_visited_calibration {
                            self.calibration_required_message = true;
                            self.calibration_required_timer = Some(std::time::Instant::now());
                            continue;
                        }

                        // Send the command to the drone
                        let message = Message { command, value };
                        let serialized = serialize_message(&message);
                        println!("Sending bytes to drone: {:?}\n", serialized);

                        if let Ok(mut serial) =
                            SerialPort::open(PathBuf::from("/dev/ttyUSB0"), 115200)
                        {
                            let _ = serial.write_all(&serialized);
                        }

                        println!(
                            "Sending Command: {}, Value: {}",
                            get_command_name_rest(command),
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

    /// Shows warning when joystick is not neutral while trying to switch from safe state
    fn show_joystick_not_neutral_message(&mut self, ui: &mut egui::Ui) {
        let mut serial_data = self.serial_data.lock().unwrap();

        if serial_data.joystick_not_neutral_message {
            ui.colored_label(
                Color32::from_rgb(255, 100, 100),
                "⚠️ Cannot switch - joystick not in neutral position!",
            );

            // Delete after 1 second
            if let Some(timer) = serial_data.joystick_not_neutral_timer {
                if timer.elapsed() >= std::time::Duration::from_secs(1) {
                    serial_data.joystick_not_neutral_message = false;
                    serial_data.joystick_not_neutral_timer = None;
                }
            }
        }
    }

    /// Shows calibration requirement warning
    fn show_calibration_required_message(&mut self, ui: &mut egui::Ui) {
        if self.calibration_required_message {
            ui.colored_label(
                Color32::from_rgb(255, 100, 100),
                "⚠️ You must visit Calibration mode before entering this state!",
            );

            // Delete after 1 second
            if let Some(timer) = self.calibration_required_timer {
                if timer.elapsed() >= std::time::Duration::from_secs(1) {
                    self.calibration_required_message = false;
                    self.calibration_required_timer = None;
                }
            }
        }
    }

    /// Renders the safe mode window
    fn show_safe_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            // Show calibration instructions if needed
            if self.show_calibration_message {
                Frame::group(ui.style())
                    .fill(Color32::from_rgba_unmultiplied(30, 30, 30, 200))
                    .rounding(5.0)
                    .show(ui, |ui| {
                        ui.vertical_centered(|ui| {
                            ui.heading("🎮 Joystick Calibration Required");
                            ui.separator();
                            ui.label("Please follow these steps every time you disconnect and reconnect the joystick:");
                            ui.label("Please perform the following steps:");
                            ui.label("1. Move throttle stick fully up and down");
                            ui.label("2. Move roll/pitch stick in all directions");
                            ui.label("3. Return both sticks to center position");
                            ui.add_space(10.0);
                            ui.colored_label(
                                Color32::LIGHT_BLUE,
                                "This message will disappear when the joystick calibration is complete"
                            );
                        });
                    });
                ui.add_space(20.0);
            }

            self.show_joystick_not_neutral_message(ui);
            self.show_calibration_required_message(ui);

            // Mode selection buttons
            Frame::group(ui.style())
                .fill(ui.style().visuals.extreme_bg_color)
                .rounding(5.0)
                .show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        ui.heading("🚦 Mode Transitions");
                        ui.separator();
                        ui.add_space(5.0);

                        ui.horizontal_wrapped(|ui| {
                            if ui.button("🛠️ Manual Mode").clicked() {
                                send_mode_command(MANUAL_MODE);
                            }
                            if ui.button("🔧 Calibration Mode").clicked() {
                                send_mode_command(CALIBRATION_MODE);
                            }
                            if ui.button("🌀 Yaw-Controlled Mode").clicked() {
                                if !self.has_visited_calibration {
                                    self.calibration_required_message = true;
                                    self.calibration_required_timer = Some(std::time::Instant::now());
                                } else {
                                    send_mode_command(YAW_CONTROLLED_MODE);
                                }
                            }
                            if ui.button("🚀 Full-Control Mode").clicked() {
                                if !self.has_visited_calibration {
                                    self.calibration_required_message = true;
                                    self.calibration_required_timer = Some(std::time::Instant::now());
                                } else {
                                    send_mode_command(FULL_CONTROL_MODE);
                                }
                            }
                            if ui.button("⚠️ Panic Mode").clicked() {
                                send_mode_command(KB_PANIC_MODE);
                            }
                            if ui.button("📟 Raw-sensing Mode").clicked() {
                                if !self.has_visited_calibration {
                                    self.calibration_required_message = true;
                                    self.calibration_required_timer = Some(std::time::Instant::now());
                                } else {
                                    send_mode_command(RAW_SENSING_MODE);
                                    self.current_window = AppWindow::RawSensing;
                                }
                            }
                            if ui.button("Read Logs").clicked() {
                                send_mode_command(READ_LOGS);
                            }
                        });
                    });
                });

            ui.add_space(15.0);
            self.show_serial_data_section(ui);
        });
    }

    /// Renders windows for all modes except Safe/Panic
    fn show_other_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                // Return to safe button
                if ui.button("Return to Safe State").clicked() {
                    send_mode_command(EXIT);
                }

                // Button when in Full-Control or Raw-sensing mode
                if self.current_window == AppWindow::FullControl
                    || self.current_window == AppWindow::RawSensing
                {
                    if ui.button("🚀 Switch to Height Control Mode").clicked() {
                        send_mode_command(HEIGHT_CONTROL_MODE);
                        self.current_window = AppWindow::HeightControl;
                    }
                }

                // Buttons to switch from Height-Control to Full-Control or Raw-sensing
                if self.current_window == AppWindow::HeightControl {
                    ui.horizontal(|ui| {
                        if ui.button("Switch to Full Control Mode").clicked() {
                            send_mode_command(FULL_CONTROL_MODE);
                            self.current_window = AppWindow::FullControl;
                        }
                        if ui.button("Switch to Raw Sensing Mode").clicked() {
                            send_mode_command(RAW_SENSING_MODE);
                            self.current_window = AppWindow::RawSensing;
                        }
                    });
                    ui.add_space(10.0);
                }
            });

            ui.separator();
            ui.add_space(10.0);

            if self.current_window == AppWindow::HeightControl {
                // Show appropriate barometer plot
                ui.collapsing("📊 Barometer Readings Over Time", |ui| {
                    use egui_plot::{Line, Plot, PlotPoints};

                    // Calculate min and max Y (Pressure) from the data
                    let (y_min, y_max) = self
                        .barometer_history
                        .iter()
                        .fold((f64::MAX, f64::MIN), |(min, max), point| {
                            (min.min(point[1]), max.max(point[1]))
                        });

                    // Add a bit of padding for visual comfort
                    let padding = 50.0;
                    let y_min_padded = y_min - padding;
                    let y_max_padded = y_max + padding;

                    // Manual legend
                    ui.horizontal(|ui| {
                        ui.label("Legend:");
                        ui.colored_label(Color32::from_rgb(100, 200, 100), "Pressure (Pa)");
                    });

                    Plot::new("barometer_plot")
                        .height(250.0)
                        .width(ui.available_width())
                        .view_aspect(2.0)
                        .include_y(y_min_padded)
                        .include_y(y_max_padded)
                        .y_axis_label("Pressure (Pa)")
                        .x_axis_label("Time (s)")
                        .show(ui, |plot_ui| {
                            let bar_line =
                                Line::new(PlotPoints::from(self.barometer_history.clone()))
                                    .color(Color32::from_rgb(100, 200, 100))
                                    .width(2.5);

                            plot_ui.line(bar_line);
                        });
                });
                ui.add_space(10.0);
            }

            // Show the error plots
            if self.current_window == AppWindow::YawControlled
                || self.current_window == AppWindow::FullControl
                || self.current_window == AppWindow::HeightControl
                || self.current_window == AppWindow::RawSensing
            {
                // Pitch & Roll Error Plot
                ui.collapsing("📊 Pitch & Roll Error Over Time", |ui| {
                    use egui_plot::{Line, Plot, PlotPoints};

                    ui.horizontal(|ui| {
                        ui.label("Legend:");
                        ui.colored_label(Color32::from_rgb(255, 200, 50), "Pitch Error");
                        ui.colored_label(Color32::from_rgb(255, 100, 100), "Roll Error");
                    });

                    Plot::new("pitch_roll_error_plot")
                        .height(250.0)
                        .width(ui.available_width())
                        .view_aspect(2.0)
                        .include_y(Y_AXIS_MIN)
                        .include_y(Y_AXIS_MAX)
                        .y_axis_label("Error (rad)")
                        .x_axis_label("Time (s)")
                        .show(ui, |plot_ui| {
                            let pitch_line =
                                Line::new(PlotPoints::from(self.pitch_error_history.clone()))
                                    .color(Color32::from_rgb(255, 200, 50))
                                    .width(2.5);

                            let roll_line =
                                Line::new(PlotPoints::from(self.roll_error_history.clone()))
                                    .color(Color32::from_rgb(255, 100, 100))
                                    .width(2.5);

                            plot_ui.line(pitch_line);
                            plot_ui.line(roll_line);
                        });
                });
                ui.add_space(10.0);

                // Yaw Error Plot
                ui.collapsing("📊 Yaw Error Over Time", |ui| {
                    use egui_plot::{Line, Plot, PlotPoints};

                    ui.horizontal(|ui| {
                        ui.label("Legend:");
                        ui.colored_label(Color32::from_rgb(100, 150, 255), "Yaw Error");
                    });

                    Plot::new("yaw_error_plot")
                        .height(250.0)
                        .width(ui.available_width())
                        .view_aspect(2.0)
                        .include_y(YAW_AXIS_MIN)
                        .include_y(YAW_AXIS_MAX)
                        .y_axis_label("Error (deg)")
                        .x_axis_label("Time (s)")
                        .show(ui, |plot_ui| {
                            let yaw_line =
                                Line::new(PlotPoints::from(self.yaw_error_history.clone()))
                                    .color(Color32::from_rgb(100, 150, 255)) // Blue color
                                    .width(2.5);

                            plot_ui.line(yaw_line);
                        });
                });
                ui.add_space(10.0);
            }

            // Buttons for PID tuning
            if self.current_window == AppWindow::YawControlled
                || self.current_window == AppWindow::FullControl
                || self.current_window == AppWindow::HeightControl
                || self.current_window == AppWindow::RawSensing
            {
                CollapsingHeader::new("⚙️ Control Tuning")
                    .default_open(true)
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            if ui.button("KP +").clicked() {
                                send_mode_command(KP_CONST_PLUS);
                            }
                            if ui.button("KP -").clicked() {
                                send_mode_command(KP_CONST_MINUS);
                            }
                            if ui.button("KI +").clicked() {
                                send_mode_command(KI_CONST_PLUS);
                            }
                            if ui.button("KI -").clicked() {
                                send_mode_command(KI_CONST_MINUS);
                            }
                            if ui.button("KD +").clicked() {
                                send_mode_command(KD_CONST_PLUS);
                            }
                            if ui.button("KD -").clicked() {
                                send_mode_command(KD_CONST_MINUS);
                            }
                        });
                    });
                ui.add_space(10.0);
            }

            // Show serial data
            self.show_serial_data_section(ui);
        });
    }

    /// Renders the panic mode window
    fn show_panic_window(&mut self, ctx: &egui::Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.vertical_centered(|ui| {
                ui.add_space(20.0);
                // Panic warning heading in red
                ui.heading(
                    egui::RichText::new("🚨 PANIC MODE")
                        .color(Color32::RED)
                        .strong()
                        .size(26.0),
                );
                ui.separator();
                ui.label("The drone is in PANIC mode. Immediate action may be required.");
                ui.add_space(20.0);

                // Show serial data
                self.show_serial_data_section(ui);
                ui.add_space(20.0);

                // Return to safe button
                if ui.button("Return to Safe State").clicked() {
                    send_mode_command(EXIT);
                }
            });
        });
    }

    /// Displays all serial data in collapsible sections
    fn show_serial_data_section(&self, ui: &mut egui::Ui) {
        Frame::group(ui.style())
            .fill(ui.style().visuals.window_fill())
            .rounding(5.0)
            .show(ui, |ui| {
                ui.heading("📡 Serial Data");
                ui.separator();

                let serial_data = self.serial_data.lock().unwrap();

                // Motor speeds display
                if let Some(mtr) = &serial_data.mtr {
                    CollapsingHeader::new("🚀 Motor Speeds")
                        .default_open(true)
                        .show(ui, |ui| {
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
                        });
                }

                // ypr value display
                if let Some(ypr) = &serial_data.ypr {
                    CollapsingHeader::new("🧭 Yaw, Pitch, Roll")
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(format!("Yaw: {:.5}", ypr[0]));
                                ui.label(format!("Pitch: {:.5}", ypr[1]));
                                ui.label(format!("Roll: {:.5}", ypr[2]));
                            });
                        });
                }

                // Accelorometer display
                if let Some(acc) = &serial_data.acc {
                    CollapsingHeader::new("📈 Accelerometer")
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(format!("X: {}", acc[0]));
                                ui.label(format!("Y: {}", acc[1]));
                                ui.label(format!("Z: {}", acc[2]));
                            });
                        });
                }

                // Battery display with warning
                if let Some(bat) = serial_data.bat {
                    let is_low = bat <= 1050 && bat >= 400;
                    CollapsingHeader::new("🔋 Battery")
                        .default_open(true)
                        .show(ui, |ui| {
                            let battery_progress = (bat as f32 / 1250.0).clamp(0.0, 1.0);
                            ui.add(
                                ProgressBar::new(battery_progress)
                                    .desired_width(150.0)
                                    .fill(if is_low {
                                        Color32::RED
                                    } else {
                                        Color32::LIGHT_BLUE
                                    }),
                            );

                            ui.label(
                                egui::RichText::new(format!("Battery level: {}", bat))
                                    .color(if is_low { Color32::RED } else { Color32::WHITE }),
                            );

                            if is_low {
                                ui.label(
                                    egui::RichText::new("⚠️ Warning: Battery critically low!")
                                        .color(Color32::RED),
                                );
                            }
                        });
                }

                // Barometer display
                if let Some(bar) = serial_data.bar {
                    // Barometer section
                    CollapsingHeader::new("🌡️ Barometer")
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.label(format!("{} Pa", bar));
                        });
                }

                // Control Errors display for certain states
                if let Some(state) = &serial_data.state {
                    if state == "FullControl"
                        || state == "Calibration"
                        || state == "YawControl"
                        || state == "HeightControl"
                        || state == "RawSensing"
                    {
                        // Error values section
                        CollapsingHeader::new("📉 Control Errors")
                            .default_open(true)
                            .show(ui, |ui| {
                                if let Some(yaw_error) = serial_data.yaw_error {
                                    ui.horizontal(|ui| {
                                        ui.label("Yaw Error:");
                                        ui.label(format!("{:.5}", yaw_error));
                                    });
                                }
                                if let Some(pitch_error) = serial_data.pitch_error {
                                    ui.horizontal(|ui| {
                                        ui.label("Pitch Error:");
                                        ui.label(format!("{:.5}", pitch_error));
                                    });
                                }
                                if let Some(roll_error) = serial_data.roll_error {
                                    ui.horizontal(|ui| {
                                        ui.label("Roll Error:");
                                        ui.label(format!("{:.5}", roll_error));
                                    });
                                }
                            });

                        // PID values section
                        if state == "YawControl"
                            || state == "FullControl"
                            || state == "RawSensing"
                            || state == "HeightControl"
                            || state == "ReadLogs"
                        {
                            CollapsingHeader::new("⚙️ PID Values")
                                .default_open(true)
                                .show(ui, |ui| {
                                    if let (Some(yaw_kp), Some(yaw_ki), Some(yaw_kd)) = (
                                        serial_data.pid_yaw_kp,
                                        serial_data.pid_yaw_ki,
                                        serial_data.pid_yaw_kd,
                                    ) {
                                        ui.horizontal(|ui| {
                                            ui.label("Yaw kp:");
                                            ui.label(format!("{:.1}", yaw_kp));
                                        });
                                        ui.horizontal(|ui| {
                                            ui.label("Yaw ki:");
                                            ui.label(format!("{:.1}", yaw_ki));
                                        });
                                        ui.horizontal(|ui| {
                                            ui.label("Yaw kd:");
                                            ui.label(format!("{:.1}", yaw_kd));
                                        });
                                    }

                                    if state == "FullControl"
                                        || state == "RawSensing"
                                        || state == "ReadLogs"
                                    {
                                        if let (Some(pitch_kp), Some(pitch_ki), Some(pitch_kd)) = (
                                            serial_data.pid_pitch_roll_kp,
                                            serial_data.pid_pitch_roll_ki,
                                            serial_data.pid_pitch_roll_kd,
                                        ) {
                                            ui.separator();
                                            ui.horizontal(|ui| {
                                                ui.label("Pitch/Roll kp:");
                                                ui.label(format!("{:.1}", pitch_kp));
                                            });
                                            ui.horizontal(|ui| {
                                                ui.label("Pitch/Roll ki:");
                                                ui.label(format!("{:.1}", pitch_ki));
                                            });
                                            ui.horizontal(|ui| {
                                                ui.label("Pitch/Roll kd:");
                                                ui.label(format!("{:.1}", pitch_kd));
                                            });
                                        }
                                    } else if state == "HeightControl" {
                                        if let (Some(pitch_kp), Some(pitch_ki), Some(pitch_kd)) = (
                                            serial_data.pid_pitch_roll_kp,
                                            serial_data.pid_pitch_roll_ki,
                                            serial_data.pid_pitch_roll_kd,
                                        ) {
                                            ui.separator();
                                            ui.horizontal(|ui| {
                                                ui.label("Height kp:");
                                                ui.label(format!("{:.1}", pitch_kp));
                                            });
                                            ui.horizontal(|ui| {
                                                ui.label("Height ki:");
                                                ui.label(format!("{:.1}", pitch_ki));
                                            });
                                            ui.horizontal(|ui| {
                                                ui.label("Height kd:");
                                                ui.label(format!("{:.1}", pitch_kd));
                                            });
                                        }
                                    }
                                });
                        }
                    }
                }

                // Display the keyboard YPRL values.
                if self.current_window == AppWindow::Safe
                    || self.current_window == AppWindow::Manual
                    || self.current_window == AppWindow::YawControlled
                    || self.current_window == AppWindow::FullControl
                    || self.current_window == AppWindow::HeightControl
                    || self.current_window == AppWindow::RawSensing
                    || self.current_window == AppWindow::ReadLogs
                {
                    if let Some(kb) = &serial_data.keyboard_yprl {
                        ui.add_space(20.0);
                        CollapsingHeader::new("Keyboard Values")
                            .default_open(true)
                            .show(ui, |ui| {
                                Grid::new("keyboard_values_grid")
                                    .num_columns(4)
                                    .striped(true)
                                    .show(ui, |ui| {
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
                            });
                    }
                }
            });
    }
}

/// Applies custom UI styling
pub fn customize_style(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();

    style.text_styles.insert(
        egui::TextStyle::Heading,
        egui::FontId::new(24.0, egui::FontFamily::Proportional),
    );
    style.text_styles.insert(
        egui::TextStyle::Body,
        egui::FontId::new(16.0, egui::FontFamily::Proportional),
    );

    style.spacing.item_spacing = egui::vec2(10.0, 10.0);
    style.spacing.button_padding = egui::vec2(10.0, 6.0);

    ctx.set_style(style);
}
