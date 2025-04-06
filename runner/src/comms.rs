use postcard::{from_bytes, to_stdvec};
use serde::{Deserialize, Serialize};
use std::io::Write;
use std::path::PathBuf;
use tudelft_serial_upload::serial2::SerialPort;

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub(crate) struct Message {
    pub(crate) command: i16,
    pub(crate) value: i16,
}

// Serialize a Message into a byte vector, append checksum and newline
pub(crate) fn serialize_message(message: &Message) -> Vec<u8> {
    let mut serialized = to_stdvec(message).unwrap(); // Convert Message to Vec<u8>
    let checksum = calculate_checksum(&serialized); // Compute checksum

    serialized.push(checksum); // Add checksum at the end
    serialized.push(b'\n'); // End message with newline
    serialized
}

pub(crate) fn deserialize_message(buffer: &mut Vec<u8>) -> Option<String> {
    let mut result = String::new();

    while buffer.len() >= 4 {
        // Wait until Start-of-Message (SOM, 0x02) is found
        if buffer[0] != 0x02 {
            buffer.remove(0);
            eprintln!("dropping bytes till SOM is found");
            continue;
        }

        let msg_len = buffer[1] as usize;
        let total_len = msg_len + 4; // SOM + length + checksum + newline

        // Not enough data yet; wait for full message
        if buffer.len() < total_len {
            break;
        }

        let message_bytes = &buffer[2..2 + msg_len];
        let received_checksum = buffer[2 + msg_len];

        // Validate checksum
        if calculate_checksum(&message_bytes) != received_checksum {
            eprintln!("Checksum mismatch, ignoring message");
            buffer.drain(0..total_len); // Remove invalid message
            continue;
        }

        // Attempt to deserialize the valid message
        let deserialized = from_bytes::<String>(&message_bytes).ok();
        buffer.drain(0..total_len); // Remove processed message

        if let Some(msg) = deserialized {
            result.push_str(&msg);
        }
    }

    if result.is_empty() {
        None
    } else {
        Some(result)
    }
}

// Simple additive checksum calculation (wrapping on overflow)
fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &byte| acc.wrapping_add(byte))
}

// Send a mode command via serial connection
pub(crate) fn send_mode_command(mode: i16) {
    let mode_message = Message {
        command: mode,
        value: 0,
    };

    let serialized = serialize_message(&mode_message);
    println!("Sending Mode Command: {:?}", serialized);

    // Open serial port and send message
    let mut serial = SerialPort::open(PathBuf::from("/dev/ttyUSB0"), 115200).unwrap();
    serial.write_all(&serialized).unwrap();
}

// An simple message sender using any writable stream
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
