use std::env::args;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;
use gilrs::Gilrs;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};
use tudelft_serial_upload::serial2::SerialPort;

mod joystick;
mod keyboard;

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
        joystick::read_joystick(gilrs_clone);
    });

    // Spawn a thread for reading keyboard events.
    thread::spawn(move || {
        keyboard::read_keyboard();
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