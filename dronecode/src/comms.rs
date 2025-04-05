use alloc::format;
use alloc::string::ToString;
// use core::sync::atomic::{AtomicBool, Ordering};
use postcard::{from_bytes, to_slice};
use serde::{Deserialize, Serialize};
use tudelft_quadrupel::uart::{receive_bytes, send_bytes};

// Flag to track if a message is currently being sent
// static TX_IN_PROGRESS: AtomicBool = AtomicBool::new(false);

#[derive(Serialize, Deserialize, Clone)]
pub(crate) struct MessageWithChecksum {
    message: Message,
    checksum: u8,
}

#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub(crate) struct Message {
    pub(crate) command: i16,
    pub(crate) value: i16,
}

impl Message {
    pub fn new() -> Message {
        Message {
            command: 9,
            value: 0,
        }
    }
}

pub(crate) fn check_for_input() -> Option<Message> {
    let mut buf = [0u8; 255];
    let idx = receive_bytes(&mut buf);
    if idx > 0 {
        if buf[idx - 1] == b'\n' {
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
            send_bytes(format!("Last byte is : {}, ignoring message\n", buf[idx - 1]).as_bytes());
        }
    }
    None
}

fn verify_checksum(data: &[u8], checksum: u8) -> bool {
    // send_bytes(format!("Expected checksum: {}", checksum).as_bytes());
    // send_bytes(format!("Calculated checksum: {}", calculate_checksum(data)).as_bytes());
    calculate_checksum(data) == checksum
}

fn calculate_checksum(data: &[u8]) -> u8 {
    data.iter().fold(0, |acc, &x| acc.wrapping_add(x))
}

pub(crate) fn send_bytes_serialized(log_msg: &[u8]) {
    let mut buffer = [0u8; 64]; // Adjust buffer size as needed
    if let Ok(serialized) = to_slice(log_msg, &mut buffer) {
        let checksum = calculate_checksum(serialized);
        let len = serialized.len() as u8; // Ensure message length fits in one byte

        // Create a combined buffer on the stack
        let mut combined = [0u8; 68]; // Account for length, checksum, newline
        combined[0] = 0x02; // Start-of-Message (SOM) byte
        combined[1] = len; // Message length byte
        combined[2..2 + len as usize].copy_from_slice(serialized);
        combined[2 + len as usize] = checksum;
        combined[3 + len as usize] = b'\n';

        send_bytes(&combined[..4 + len as usize]);

        // delay_some_cycles(10000);
    } else {
        send_bytes(b"Serialization failed\n");
    }
}

// fn delay_some_cycles(cycles: u32) {
//     for _ in 0..cycles {
//         core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
//     }
// }
