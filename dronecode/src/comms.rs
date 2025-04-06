use alloc::format;
use alloc::string::ToString;
use postcard::{from_bytes, to_slice};
use serde::{Deserialize, Serialize};
use tudelft_quadrupel::uart::{receive_bytes, send_bytes};

/// Message wrapper that includes a checksum for verification
#[derive(Serialize, Deserialize, Clone)]
pub(crate) struct MessageWithChecksum {
    message: Message,
    checksum: u8,
}

/// Basic message structure for drone commands
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub(crate) struct Message {
    pub(crate) command: i16,
    pub(crate) value: i16,
}

impl Message {
    /// Creates a new default Message (neutral command)
    pub fn new() -> Message {
        Message {
            command: 9, // Default to neutral command
            value: 0,
        }
    }
}

/// Checks for incoming serial messages and validates them
pub(crate) fn check_for_input() -> Option<Message> {
    let mut buf = [0u8; 255];
    let idx = receive_bytes(&mut buf);
    if idx > 0 {
        // Verify message ends with newline
        if buf[idx - 1] == b'\n' {
            // Deserialize and verify checksum
            if let Ok(wrapped) = from_bytes::<MessageWithChecksum>(&buf[..idx - 1]) {
                if verify_checksum(&buf[..idx - 2], wrapped.checksum) {
                    return Some(wrapped.message);
                } else {
                    send_bytes(
                        "Checksum check failed, ignoring message\n"
                            .to_string()
                            .as_bytes(),
                    );
                }
            } else {
                send_bytes(
                    "Deserialization failed, ignoring message\n"
                        .to_string()
                        .as_bytes(),
                );
            }
        } else {
            // Log malformed message
            send_bytes(format!("Last byte is : {}, ignoring message\n", buf[idx - 1]).as_bytes());
        }
    }
    None    // No valid message received
}

/// Verifies message integrity using checksum
fn verify_checksum(data: &[u8], checksum: u8) -> bool {
    // send_bytes(format!("Expected checksum: {}", checksum).as_bytes());
    // send_bytes(format!("Calculated checksum: {}", calculate_checksum(data)).as_bytes());
    calculate_checksum(data) == checksum
}

/// Calculates simple checksum by summing all bytes
fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &x| acc.wrapping_add(x))
}

/// Serializes and sends data with framing and checksum
pub(crate) fn send_bytes_serialized(log_msg: &[u8]) {
    let mut buffer = [0u8; 64]; // Serialization buffer
    
    if let Ok(serialized) = to_slice(log_msg, &mut buffer) {
        let checksum = calculate_checksum(serialized);
        let len = serialized.len() as u8; // Ensure message length fits in one byte

        // Create framed message:
        // [SOM][LEN][DATA][CHECKSUM][EOM]
        let mut combined = [0u8; 68];
        combined[0] = 0x02; // Start-of-Message (SOM) byte
        combined[1] = len; // Message length byte
        combined[2..2 + len as usize].copy_from_slice(serialized); // Payload
        combined[2 + len as usize] = checksum;  // Checksum
        combined[3 + len as usize] = b'\n'; // End-of-Marker

        send_bytes(&combined[..4 + len as usize]);

        // delay_some_cycles(10000);
    } else {
        send_bytes(b"Serialization failed\n");
    }
}