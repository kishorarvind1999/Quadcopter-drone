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

mod joystick;
mod keyboard;
mod constants;

use crate::joystick::{get_command_name, read_joystick_ui, JoystickState};
use crate::keyboard::{read_keyboard_ui, KeyboardState};
use crate::comms::{serialize_message, send_mode_command};

/// Our UI application
struct MyApp {
    joystick_state: Arc<Mutex<JoystickState>>,
    keyboard_state: Arc<Mutex<KeyboardState>>,
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let joystick = self.joystick_state.lock().unwrap();
        let keyboard = self.keyboard_state.lock().unwrap();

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

        // Central panel for mode transition buttons
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("🚦 Mode Transitions");
            ui.separator();

            // Use a grid to organize buttons
            egui::Grid::new("mode_buttons_grid")
                .num_columns(2) // Two columns for the grid
                .spacing([40.0, 10.0]) // Horizontal and vertical spacing
                .show(ui, |ui| {
                    if ui.button("🛠️ Manual Mode").clicked() {
                        send_mode_command(MANUAL_MODE);
                    }
                    if ui.button("🔧 Calibration Mode").clicked() {
                        send_mode_command(CALIBRATION_MODE);
                    }
                    ui.end_row(); // End the first row

                    if ui.button("🌀 Yaw-Controlled Mode").clicked() {
                        send_mode_command(YAW_CONTROLLED_MODE);
                    }
                    if ui.button("🚀 Full-Control Mode").clicked() {
                        send_mode_command(FULL_CONTROL_MODE);
                    }
                    ui.end_row(); // End the second row
                });

            // Add some spacing at the bottom
            ui.add_space(20.0);
        });

        ctx.request_repaint();
    }
}

fn main() {
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // Initialize gilrs for joystick events.
    let gilrs = Arc::new(Mutex::new(Gilrs::new().unwrap()));

    // Create shared state for joystick and keyboard.
    let joystick_state = Arc::new(Mutex::new(joystick::JoystickState::default()));
    let keyboard_state = Arc::new(Mutex::new(keyboard::KeyboardState::default()));

    // Open the serial port and wrap it in an Arc<Mutex> for shared access.
    let serial_port = Arc::new(Mutex::new(SerialPort::open(port.clone(), 115200).unwrap()));

    // Spawn a thread to read serial data.
    let serial_port_clone = Arc::clone(&serial_port);
    thread::spawn(move || {
        read_serial_data(serial_port_clone);
    });

    // Spawn a thread for joystick events.
    let gilrs_clone = Arc::clone(&gilrs);
    let js_state_clone = Arc::clone(&joystick_state);
    let joystick_port = Arc::clone(&serial_port);
    thread::spawn(move || {
        read_joystick_ui(gilrs_clone, joystick_port, js_state_clone);
    });

    // Spawn a thread for keyboard events.
    let kb_state_clone = Arc::clone(&keyboard_state);
    let keyboard_port = Arc::clone(&serial_port);
    thread::spawn(move || {
        keyboard::read_keyboard_ui(keyboard_port, kb_state_clone);
    });

    // Spawn a thread to send acknowledge messages every 50 ms.
    let acknowledge_port = Arc::clone(&serial_port);
    thread::spawn(move || {
        let acknowledge_message = Message {
            command: ACKNOWLEDGE_MESSAGE,
            value: 0, // You can customize the value if needed
        };
        let serialized = serialize_message(&acknowledge_message);

        loop {
            // Send the acknowledge message
            let mut serial = acknowledge_port.lock().unwrap();
            if let Err(e) = serial.write_all(&serialized) {
                eprintln!("Failed to send acknowledge message: {:?}", e);
            }

            // Wait for 50 ms
            thread::sleep(Duration::from_millis(50));
        }
    });

    // Launch the UI.
    let app = MyApp {
        joystick_state,
        keyboard_state,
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
fn read_serial_data(serial_port: Arc<Mutex<SerialPort>>) {
    let mut buf = [0u8; 255];
    loop {
        let mut serial = serial_port.lock().unwrap();
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                print!("{}", String::from_utf8_lossy(&buf[..num]));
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