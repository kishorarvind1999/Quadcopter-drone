use postcard::{from_bytes, to_stdvec};
use serde::{Deserialize, Serialize};
use tudelft_serial_upload::serial2::SerialPort;
use std::path::PathBuf;
use std::io::Write;

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub(crate) struct Message {
    pub(crate) command: i16,
    pub(crate) value: i16,
}

pub(crate) fn serialize_message(message: &Message) -> Vec<u8> {
    let mut serialized = to_stdvec(message).unwrap(); // Serialize message to a Vec<u8>
    let checksum = calculate_checksum(&serialized); // Calculate checksum for serialized data

    serialized.push(checksum); // Append checksum
    serialized.push(b'\n'); // Append newline character
    serialized
}

pub(crate) fn deserialize_message(buffer: &mut Vec<u8>) -> Option<String> {
    let mut result = String::new();

    while buffer.len() >= 4 {

        //drop bytes until SOM(start of message) is found
        if buffer[0] != 0x02 {
            buffer.remove(0);
            eprintln!("dropping bytes till SOM is found");
            continue;
        }

        let msg_len = buffer[1] as usize;
        let total_len = msg_len + 4; // SOM + msg_length + checksum + newline

        //wait for more data (msg is sent in 2 or more chunks)
        if buffer.len() < total_len {
            break;
        }

        let message_bytes = &buffer[2..2 + msg_len];
        let received_checksum = buffer[2 + msg_len];

        if calculate_checksum(&message_bytes) != received_checksum {
            eprintln!("Checksum mismatch, ignoring message");
            buffer.drain(0..total_len); //remove bad msg
            continue;
        }

        let deserialized = from_bytes::<String>(&message_bytes).ok();
        buffer.drain(0..total_len); //remove processed msg

        if let Some(msg) = deserialized {
            result.push_str(&msg);
        }
    }

    if result.is_empty() {
        None
    }
    else {
        Some(result)
    }
}

fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &byte| acc.wrapping_add(byte))
}

pub(crate) fn send_mode_command(mode: i16) {
    let mode_message = Message {
        command: mode,
        value: 0,
    };

    let serialized = serialize_message(&mode_message);
    println!("Sending Mode Command: {:?}", serialized);

    let mut serial = SerialPort::open(PathBuf::from("/dev/ttyUSB0"), 115200).unwrap();
    serial.write_all(&serialized).unwrap();
}

pub fn send_message(serial: &mut impl Write, message: &Message) {
    let serialized = serialize_message(message);

    println!(
        "[Comms] Sending Message -> Command: {}, Value: {}",
        message.command, message.value
    );

    println!("[Comms] Final Serialized Data -> {:?}\n", serialized);

    if let Err(e) = serial.write_all(&serialized) {
        eprintln!("[Comms] ERROR: Failed to send message: {:?}", e);
    }
}
