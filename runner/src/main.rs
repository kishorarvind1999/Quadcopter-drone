use std::env::args;
use std::fs::File;
use std::io::Read;
use std::os::unix::io::AsRawFd;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::thread;
use std::time::Duration;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};
use tudelft_serial_upload::serial2::SerialPort;

#[repr(C)]
#[derive(Debug)]
struct JsEvent {
    time: u32,
    value: i16,
    event_type: u8,
    number: u8,
}

const JS_EVENT_BUTTON: u8 = 0x01;
const JS_EVENT_AXIS: u8 = 0x02;

fn main() {
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // start_interface(&port);


    // Spawn a thread for reading serial data
    thread::spawn(move || {
        read_serial_data(port);
    });

    // Spawn a thread for reading joystick data
    thread::spawn(|| {
        read_joystick("/dev/input/js0");
    });

    // Keep the main thread alive
    loop {
        thread::sleep(Duration::from_secs(1));
    }
}

// Reads drone data from the serial port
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

// Reads joystick input from /dev/input/js0
fn read_joystick(device: &str) {
    let mut file = match File::open(device) {
        Ok(f) => f,
        Err(_) => {
            eprintln!("Joystick not found at {}", device);
            return;
        }
    };

    let mut buffer = [0u8; std::mem::size_of::<JsEvent>()];
    loop {
        if let Ok(_) = file.read_exact(&mut buffer) {
            let event: JsEvent = unsafe { std::ptr::read(buffer.as_ptr() as *const _) };

            match event.event_type {
                JS_EVENT_BUTTON => {
                    println!("Button {}: {}", event.number, event.value);
                }
                JS_EVENT_AXIS => {
                    println!("Axis {} moved: {}", event.number, event.value);
                }
                _ => {}
            }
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
