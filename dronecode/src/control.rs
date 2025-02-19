use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::format;
use alloc::string::ToString;
use postcard::from_bytes;
use serde::{Deserialize, Serialize};
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Green;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::get_motors;
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::mutex::Mutex;
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use tudelft_quadrupel::uart::{receive_bytes, send_bytes};

pub fn control_loop() -> ! {
    set_tick_frequency(100);
    let mut last = Instant::now();

    let mut buf = [0u8; 255];

    for i in 0.. {
        let _ = Blue.toggle();
        let now = Instant::now();
        let dt = now.duration_since(last);
        last = now;

        let motors = get_motors();
        let quaternion = block!(read_dmp_bytes()).unwrap();
        let ypr = YawPitchRoll::from(quaternion);
        let (accel, _) = read_raw().unwrap();
        let bat = read_battery();
        let pres = read_pressure();
        if let Some(message) = check_for_input() {
            send_bytes("Drone received message successfully\n".to_string().as_bytes());
        };

        if i % 100 == 0 {
            send_bytes(format!("DTT: {:?}ms\n", dt.as_millis()).as_bytes());
            // send_bytes(
            //     format!(
            //         "MTR: {} {} {} {}\n",
            //         motors[0], motors[1], motors[2], motors[3]
            //     )
            //     .as_bytes(),
            // );
            // send_bytes(format!("YPR {} {} {}\n", ypr.yaw, ypr.pitch, ypr.roll).as_bytes());
            // send_bytes(format!("ACC {} {} {}\n", accel.x, accel.y, accel.z).as_bytes());
            // send_bytes(format!("BAT {bat}\n").as_bytes());
            // send_bytes(format!("BAR {pres}\n").as_bytes());
            // send_bytes("\n".as_bytes());
        }

        // wait until the timer interrupt goes off again
        // based on the frequency set above
        wait_for_next_tick();
    }
    unreachable!();
}

#[derive(Serialize, Deserialize, Clone)]
struct MessageWithChecksum {
    message: Message,
    checksum: u8,
}

#[derive(Serialize, Deserialize, Debug, Clone)]
struct Message {
    command: i16,
    value: i16,
}

fn check_for_input() -> Option<Message> {
    let mut buf = [0u8; 255];
    let idx = receive_bytes(&mut buf);
    if idx > 0 {
        if buf[idx - 1] == b'\n' {
            if let Ok(wrapped) = from_bytes::<MessageWithChecksum>(&buf[..idx - 1]) {
                if verify_checksum(&buf[..idx - 2], wrapped.checksum) {
                    return Some(wrapped.message);
                } else {
                    send_bytes("Checksum check failed, ignoring message\n".to_string().as_bytes());
                }
            } else {
                send_bytes("Deserialization failed, ignoring message\n".to_string().as_bytes());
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

