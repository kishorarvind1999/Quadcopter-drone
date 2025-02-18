use std::collections::HashMap;
use std::env::args;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use gilrs::{Gilrs, Event, Axis, Button, EventType};
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};
use tudelft_serial_upload::serial2::SerialPort;

/// Stores the current state of joystick buttons and axes.
#[derive(Debug, Default)]
struct JoystickState {
    buttons: HashMap<Button, f32>, // Button -> pressed (1.0) or released (0.0)
    axes: HashMap<Axis, f32>,      // Axis -> position value (-1.0 to 1.0)
}

/// Maps joystick inputs to drone commands.
fn map_joystick_to_command(state: &JoystickState) -> Option<&'static str> {
    if let Some(throttle) = state.axes.get(&Axis::LeftStickY) {
        println!("Throttle Axis (LeftStickY): {}", throttle);  // Print the throttle value
        if *throttle > 0.5 {
            return Some("lift_up");
        } else if *throttle < -0.5 {
            return Some("lift_down");
        }
    }

    if let Some(roll) = state.axes.get(&Axis::LeftStickX) {
        if *roll > 0.5 {
            return Some("roll_up");
        } else if *roll < -0.5 {
            return Some("roll_down");
        }
    }

    if let Some(pitch) = state.axes.get(&Axis::RightStickY) {
        if *pitch > 0.5 {
            return Some("pitch_down");
        } else if *pitch < -0.5 {
            return Some("pitch_up");
        }
    }

    // Yaw control using RightStickX
    if let Some(yaw) = state.axes.get(&Axis::RightStickX) {
        if *yaw > 0.5 {
            return Some("yaw_up");
        } else if *yaw < -0.5 {
            return Some("yaw_down");
        }
    }

    // Yaw twist control using LeftStickX (as a workaround)
    if let Some(yaw_twist) = state.axes.get(&Axis::LeftStickX) {
        println!("Yaw Twist (LeftStickX): {}", yaw_twist);
        if *yaw_twist > 0.5 {
            return Some("yaw_clockwise");
        } else if *yaw_twist < -0.5 {
            return Some("yaw_counter_clockwise");
        }
    }

    None
}

fn main() {
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // Uncomment to start the interface if needed.
    // start_interface(&port);

    // Initialize the joystick library
    let gilrs = Arc::new(Mutex::new(Gilrs::new().unwrap()));

    // Spawn a thread for reading serial data (drone telemetry).
    let serial_port = port.clone();
    thread::spawn(move || {
        read_serial_data(serial_port);
    });

    // Spawn a thread for reading joystick events.
    let gilrs_clone = Arc::clone(&gilrs);
    thread::spawn(move || {
        read_joystick(gilrs_clone);
    });

    // Keep the main thread alive.
    loop {
        thread::sleep(Duration::from_secs(1));
    }
}

// Reads drone data from the serial port.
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

// Reads joystick input and maintains state.
fn read_joystick(gilrs: Arc<Mutex<Gilrs>>) {
    let mut joystick_state = JoystickState::default();

    loop {
        let mut gilrs = gilrs.lock().unwrap();

        while let Some(Event { id, event, time, .. }) = gilrs.next_event() {
            match event {
                EventType::ButtonPressed(button, _) => {
                    println!("Button Pressed: {:?}", button); // Log raw button info
                    joystick_state.buttons.insert(button, 1.0);
                }
                EventType::ButtonReleased(button, _) => {
                    println!("Button Released: {:?}", button); // Log raw button info
                    joystick_state.buttons.insert(button, 0.0);
                }
                EventType::AxisChanged(axis, value, _) => {
                    println!("Axis Changed: {:?}, Value: {}", axis, value); // Log axis events
                    joystick_state.axes.insert(axis, value);
                }
                _ => {}
            }

            if let Some(command) = map_joystick_to_command(&joystick_state) {
                println!("Joystick Command: {}", command);
            }
        }

        drop(gilrs);
        thread::sleep(Duration::from_millis(50));
    }
}

#[allow(unused)]
fn start_interface(port: &PathBuf) {
    let mut cmd = Command::new("python");
    cmd.arg("my_interface.py").arg(port.to_str().unwrap());

    match cmd.output() {
        Err(e) => {
            eprintln!("{}", e);
            exit(1);
        }
        Ok(i) if !i.status.success() => exit(i.status.code().unwrap_or(1)),
        Ok(_) => {}
    }
}
