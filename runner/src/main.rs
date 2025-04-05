use eframe::egui;
use egui::{Align, Grid, Layout, ProgressBar, Vec2};

use crate::comms::Message;
use crate::constants::*;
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
mod ui_and_keyboard;
// mod joystick;
mod comms;
mod constants;
mod serial_data_read;

// use crate::joystick::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::comms::{send_mode_command, serialize_message};
use crate::joystick_controller::{get_command_name_joystick, read_joystick_ui, JoystickState};
use crate::serial_data_read::read_serial_data;
use crate::ui_and_keyboard::{customize_style, AppWindow, MyApp, SerialData};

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
        barometer_history: Vec::new(),
        low_battery_warning: false,
        low_battery_timer: Some(std::time::Instant::now()),
        joystick_calibrated: false,
        show_calibration_message: true,
        calibration_required_message: false,
        calibration_required_timer: Some(std::time::Instant::now()),
        has_visited_calibration: false,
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
