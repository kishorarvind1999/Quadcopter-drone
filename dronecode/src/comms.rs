use alloc::format;
use alloc::string::ToString;
use postcard::{from_bytes, to_slice};
use serde::{Deserialize, Serialize};
use tudelft_quadrupel::uart::{receive_bytes, send_bytes};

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
            command: 9, //neutral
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


pub(crate) fn send_log(log_msg: &str) {
    let mut buffer = [0u8; 64]; // Adjust buffer size as needed
    if let Ok(serialized) = to_slice(log_msg, &mut buffer) {
        let checksum = calculate_checksum(serialized);
        send_bytes(serialized);
        send_bytes(&[checksum, b'\n']);
    } else {
        send_bytes(b"Serialization failed\n");
    }
}