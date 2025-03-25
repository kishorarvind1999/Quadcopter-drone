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

pub(crate) fn deserialize_message(buf: &[u8]) -> Option<String> {
    if buf.is_empty() || buf.last() != Some(&b'\n') {
        eprintln!("Error: Message does not end with newline or is empty");
        return None;
    }

    if buf.len() < 2 {
        eprintln!("Error: Received incomplete message");
        return None;
    }

    let (message_bytes, received_checksum) = buf.split_at(buf.len() - 2);
    let received_checksum = received_checksum[0];

    let calculated_checksum = calculate_checksum(message_bytes);
    if received_checksum != calculated_checksum {
        eprintln!("Checksum mismatch! Ignoring message.");
        return None;
    }

    match from_bytes::<String>(message_bytes) {
        Ok(message) => Some(message),
        Err(e) => {
            eprintln!("Deserialization failed: {:?}", e);
            None
        }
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
