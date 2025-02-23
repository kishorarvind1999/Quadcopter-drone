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
use crate::comms::serialize_message;


/// Helper function to send a mode command
fn send_mode_command(mode: i16) {
    let mode_message = Message {
        command: mode,
        value: 0,
    };

    let serialized = serialize_message(&mode_message);
    println!("Sending Mode Command: {:?}", serialized);

    let mut serial = SerialPort::open(PathBuf::from("/dev/ttyUSB0"), 115200).unwrap();
    serial.write_all(&serialized).unwrap();
}

/// Our UI application
struct MyApp {
    joystick_state: Arc<Mutex<JoystickState>>,
    keyboard_state: Arc<Mutex<KeyboardState>>,
}

impl eframe::App for MyApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let joystick = self.joystick_state.lock().unwrap();
        let keyboard = self.keyboard_state.lock().unwrap();

        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("Joystick State");
            ui.label(format!("Buttons: {:?}", joystick.buttons));
            ui.label(format!("Axes: {:?}", joystick.axes));

            let current_command_name = joystick
                .current_command
                .map(|cmd| get_command_name(cmd))
                .unwrap_or("None");
            ui.label(format!("Current Command: {}", current_command_name));

            ui.label(format!("Last Message: {:?}", joystick.last_message));

            ui.separator();
            ui.heading("Keyboard State");
            ui.label(format!("Keys: {:?}", keyboard.keys));

            // Add buttons for mode transitions
            if ui.button("Switch to Manual Mode").clicked() {
                send_mode_command(MANUAL_MODE);
            }
            if ui.button("Switch to Calibration Mode").clicked() {
                send_mode_command(CALIBRATION_MODE);
            }
            if ui.button("Switch to Yaw-Controlled Mode").clicked() {
                send_mode_command(YAW_CONTROLLED_MODE);
            }
            if ui.button("Switch to Full-Control Mode").clicked() {
                send_mode_command(FULL_CONTROL_MODE);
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
    // Create shared state for joystick and keyboard.
    let joystick_state = Arc::new(Mutex::new(joystick::JoystickState::default()));
    let keyboard_state = Arc::new(Mutex::new(keyboard::KeyboardState::default()));

    // Spawn a thread to read serial data.
    let serial_port = port.clone();
    thread::spawn(move || {
        read_serial_data(serial_port);
    });

    // Spawn a thread for joystick events.
    let gilrs_clone = Arc::clone(&gilrs);
    let js_state_clone = Arc::clone(&joystick_state);
    let joystick_port = port.clone();
    thread::spawn(move || {
        let mut serial = SerialPort::open(joystick_port, 115200).unwrap();
        read_joystick_ui(gilrs_clone, serial, js_state_clone);
    });

    // Spawn a thread for keyboard events.
    let kb_state_clone = Arc::clone(&keyboard_state);
    let mut serial = SerialPort::open(port, 115200).unwrap();
    thread::spawn(move || {
        keyboard::read_keyboard_ui(serial, kb_state_clone);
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
        Box::new(|_cc| Ok(Box::new(app))),
    )
    .unwrap();
}

/// Reads drone data from the serial port.
fn read_serial_data(port: PathBuf) {
    let mut serial = SerialPort::open(port, 115200).unwrap();
    serial.set_read_timeout(Duration::from_secs(1)).unwrap();
    let mut buf = [0u8; 255];
    loop {
        match serial.read(&mut buf) {
            Ok(num) if num > 0 => {
                print!("{}", String::from_utf8_lossy(&buf[..num]));
            }
            Err(e) => eprintln!("Serial read error: {:?}", e),
            _ => {}
        }
    }
}
