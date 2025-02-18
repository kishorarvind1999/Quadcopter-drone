use crossterm::{
    event::{self, Event, KeyCode},
    terminal::{disable_raw_mode, enable_raw_mode},
};
use postcard::{from_bytes, to_slice, to_stdvec};
use serde::{Deserialize, Serialize};
use std::env::args;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::time::Duration;
use tudelft_serial_upload::serial2::SerialPort;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};

#[derive(Serialize, Deserialize, Debug, Clone)]
struct Message {
    time: u32,
    value: i16,
}

fn main() {
    // get a filename from the command line. This filename will be uploaded to the drone
    // note that if no filename is given, the upload to the drone does not fail.
    // `upload_file_or_stop` will still try to detect the serial port on which the drone
    // is attached. This may be useful if you don't want to actually change the code on the
    // drone, but you do want to rerun your UI. In that case you simply don't provide any
    // command line parameter.
    let file = args().nth(1);
    let port = upload_file_or_stop(PortSelector::AutoManufacturer, file);

    // The code below shows a very simple start to a PC-side receiver of data from the drone.
    // You can extend this into an entire interface to the drone written in Rust. However,
    // if you are more comfortable writing such an interface in any other programming language
    // you like (for example, python isn't a bad choice), you can also call that here. The
    // commented function below gives an example of how to do that with python, but again
    // you don't need to choose python.

    // start_interface(&port);

    // open the serial port we got back from `upload_file_or_stop`. This is the same port
    // as the upload occurred on, so we know that we can communicate with the drone over
    // this port.
    let mut serial = SerialPort::open(port, 115200).unwrap();
    serial.set_read_timeout(Duration::from_secs(1)).unwrap();

    let message = Message {
        time: 0,
        value: 2000,
    };

    let mut buf = [0u8; 255];
    loop {
        //check for keyboard input
        // enable_raw_mode().unwrap(); //for reading keyboard presses immediately without input buffering
        // if event::poll(Duration::from_millis(100)).unwrap() {
        //     if let Event::Key(key_event) = event::read().unwrap() {
        //         disable_raw_mode().unwrap();
        //         println!("You pressed: {:?}", key_event.code);
        //
        //         // Convert key press to a meaningful byte
        //         if let Some(input) = key_to_byte(key_event.code) {
        //             serial.write_all(&[input]).unwrap(); //send input to the drone
        //         } else {
        //             println!("Invalid key pressed, ignoring.");
        //         }
        //     }
        // }
        // disable_raw_mode().unwrap();

        let serialized = serialize_message(&message);
        println!("Sending bytes to drone: {:?}\n", serialized);

        serial.write_all(&*serialized).unwrap();

        // infinitely print whatever the drone sends us
        if let Ok(num) = serial.read(&mut buf) {
            print!("{}", String::from_utf8_lossy(&buf[0..num]));
        }
    }
}

fn key_to_byte(k: KeyCode) -> Option<u8> {
    match k {
        KeyCode::Char('0') => Some(b'0'),              // Safe mode
        KeyCode::Char('1') => Some(b'1'),              // Panic mode
        KeyCode::Char(n @ '2'..='9') => Some(n as u8), // Random access numbers

        KeyCode::Char('a') => Some(b'A'), // Trim throttle up
        KeyCode::Char('z') => Some(b'Z'), // Trim throttle down

        KeyCode::Left => Some(b'L'),  // Trim roll up
        KeyCode::Right => Some(b'R'), // Trim roll down
        KeyCode::Up => Some(b'P'),    // Trim pitch down (stick-like)
        KeyCode::Down => Some(b'Q'),  // Trim pitch up (stick-like)

        KeyCode::Char('q') => Some(b'Y'), // Trim yaw down
        KeyCode::Char('w') => Some(b'W'), // Trim yaw up

        KeyCode::Char('u') => Some(b'U'), // Trim yaw control P up
        KeyCode::Char('j') => Some(b'J'), // Trim yaw control P down

        KeyCode::Char('i') => Some(b'I'), // Trim roll/pitch control P up
        KeyCode::Char('k') => Some(b'K'), // Trim roll/pitch control P down

        KeyCode::Char('o') => Some(b'O'), // Trim roll/pitch control D up
        KeyCode::Char('l') => Some(b'L'), // Trim roll/pitch control D down

        _ => None, // Ignore other keys
    }
}

fn serialize_message(message: &Message) -> Vec<u8> {
    let mut serialized = to_stdvec(message).unwrap(); // Serialize message to a Vec<u8>
                                                      //println!("serialized: {:?}", serialized);
    let checksum = calculate_checksum(&serialized); // Calculate checksum for serialized data

    serialized.push(checksum); // Append checksum
    serialized.push(b'\n'); // Append newline character
                            //println!("Added checksum: {}", checksum);
    serialized
}

fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &byte| acc.wrapping_add(byte))
}

#[allow(unused)]
fn start_interface(port: &PathBuf) {
    let mut cmd = Command::new("python");
    cmd
        // there must be a `my_interface.py` file of course
        .arg("my_interface.py")
        // pass the serial port as a command line parameter to the python program
        .arg(port.to_str().unwrap());

    match cmd.output() {
        Err(e) => {
            eprintln!("{}", e);
            exit(1);
        }
        Ok(i) if !i.status.success() => exit(i.status.code().unwrap_or(1)),
        Ok(_) => {}
    }
}
