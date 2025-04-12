use crate::comms;
use crate::comms::{send_bytes_serialized, Message};
use crate::constant::*;
use crate::fsm::{DroneMode, Joystick, States};
use crate::pid::{Pid, I64F34};
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::format;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::{get_motors, set_motor_max};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};

/// Main control loop running at 100Hz
pub fn control_loop() -> ! {
    // Initialize hardware and control systems
    set_tick_frequency(100); // 100Hz control loop
    set_motor_max(600); // Set maximum motor output
    let mut last = Instant::now();
    let mut drone = DroneMode::new();
    let mut message = Message::new();
    let mut joystick = Joystick::new();

    // Initialize PID controllers with tuned constants
    let mut pid_yaw = Pid::new(5, 0, 0); // Yaw control
    let mut pid_pitch = Pid::new(150, 2, 3000); // Pitch control
    let mut pid_roll = Pid::new(150, 2, 3000); // Roll control
    let mut pid_height = Pid::new(40, 8, 6); // Height control

    let mut flag = false; // Connection flag
    let mut low_battery_counter = 0; // Persistent low voltage counter

    for i in 0.. {
        // Battery monitoring and safety check
        let bat = read_battery();
        drone.bat = bat;

        if (500..=1050).contains(&bat) {
            low_battery_counter += 1;

            if low_battery_counter >= 10 {
                // Trigger panic if low voltage persists for 100ms
                // send_bytes_serialized(format!("BAT {bat}\n").as_bytes());
                drone.handle_panic_mode(&message);
                continue;
            }
        } else {
            low_battery_counter = 0; // Reset if voltage recovers
        }

        let _ = Blue.toggle(); // Heartbeat LED
        let now = Instant::now();
        let dt = now.duration_since(last).as_millis().clamp(1, 100);
        last = now;
        drone.last_dtt = I64F34::from_num(dt);
        drone.ack += 1; // Increment acknowledgement counter

        // Read sensor data
        let quaternion = block!(read_dmp_bytes()).unwrap();
        let ypr = YawPitchRoll::from(quaternion);
        let (accel, _) = read_raw().unwrap();
        let pres = read_pressure();
        let state = drone.current_mode;

        // Calculate yaw control error
        let current_yaw_rate = drone.get_yaw_rate(&ypr) * 10000; //multiply with scale to get it in range -20/20
        let desired_yaw_rate = I64F34::from_num(drone.joystick_yprl.yaw / 10); //scale yaw values from -200/200 -> -20/20
        let yaw_error = desired_yaw_rate - current_yaw_rate;

        // Process incoming commands (joystick/keyboard)
        if let Some(m) = comms::check_for_input() {
            // Handle special acknowledgement messages
            match m.command {
                ACKNOWLEDGE_MESSAGE => send_bytes_serialized("\nACK_C\n".as_bytes()),
                LIFT_NEUTRAL => send_bytes_serialized("\nACK_LF\n".as_bytes()),
                NEUTRAL => send_bytes_serialized("\nACK_N\n".as_bytes()),
                EXIT => send_bytes_serialized("\nACK_E\n".as_bytes()),
                NO_JOYSTICK_CONNECTED => {
                    // Set values if joystick disconnects
                    joystick.set_joystick_value(&Message {
                        command: LIFT_UP,
                        value: 400,
                    });
                    joystick.set_joystick_value(&Message {
                        command: PITCH_UP,
                        value: 400,
                    });
                    send_bytes_serialized("\nACK_JY\n".as_bytes());
                }
                _ => (),
            }

            message = m;
            joystick.set_joystick_value(&message); // Store joystick input
            drone.ack = 0; // Reset acknowledgement counter
            flag = false;
        }

        // Process current input and update drone state
        drone.process_input(
            &message,
            &joystick,
            &ypr,
            &mut pid_yaw,
            &mut pid_pitch,
            &mut pid_roll,
            &mut pid_height,
        );
        drone.last_yaw = ypr.yaw;

        // Mark keyboard commands as processed
        if message.command > 9 && message.command < 26
            || message.command == 27
            || message.command >= 32
        {
            message.command = KEYBOARD_AFTER;
        }

        // Safety: trigger panic if connection lost (no ack for 550ms)
        if drone.ack > 55 && !flag {
            send_bytes_serialized(
                format!(
                    "Ack is {}. This means we had lost connection between board and runner.",
                    drone.ack
                )
                .as_bytes(),
            );
            flag = true;
            drone.handle_panic_mode(&message);
        }

        let motors = get_motors();

        // reporting (10Hz)
        if i % 100 == 0 {
            // Send sensor data
            send_bytes_serialized(format!("DTT: {:?}ms\n", dt).as_bytes());
            send_bytes_serialized(
                format!(
                    "MTR: {} {} {} {}\n",
                    motors[0], motors[1], motors[2], motors[3]
                )
                .as_bytes(),
            );
            send_bytes_serialized(
                format!("YPR {} {} {}\n", ypr.yaw, ypr.pitch, ypr.roll).as_bytes(),
            );
            send_bytes_serialized(format!("ACC {} {} {}\n", accel.x, accel.y, accel.z).as_bytes());
            send_bytes_serialized(format!("BAT {bat}\n").as_bytes());
            send_bytes_serialized(format!("BAR {pres}\n").as_bytes());

            // Send control inputs in relevant modes
            if drone.current_mode == States::Safe
                || drone.current_mode == States::Manual
                || drone.current_mode == States::YawControl
                || drone.current_mode == States::FullControl
                || drone.current_mode == States::HeightControl
                || drone.current_mode == States::RawSensing
            {
                send_bytes_serialized(
                    format!(
                        "Keyboard yprl values: Y {}, P {}, R {}, L {}\n",
                        drone.keyboard_trim_yprl.yaw,
                        drone.keyboard_trim_yprl.pitch,
                        drone.keyboard_trim_yprl.roll,
                        drone.keyboard_trim_yprl.lift
                    )
                    .as_bytes(),
                );
            }

            // Send error terms in control modes
            if drone.current_mode == States::FullControl
                || drone.current_mode == States::YawControl
                || drone.current_mode == States::Calibration
                || drone.current_mode == States::HeightControl
                || drone.current_mode == States::RawSensing
                || drone.current_mode == States::ReadLogs
            {
                send_bytes_serialized(format!("Yaw error: {}\n", yaw_error).as_bytes());
                send_bytes_serialized(
                    format!("Pitch error: {}\n", drone.ypr_setpoint.pitch - ypr.pitch).as_bytes(),
                );
                send_bytes_serialized(
                    format!("Roll error: {}\n", drone.ypr_setpoint.roll - ypr.roll).as_bytes(),
                );
            }

            send_bytes_serialized(format!("State: {:?}\n", state).as_bytes());

            // Send PID constants for current mode
            if drone.current_mode == States::YawControl {
                send_bytes_serialized(
                    format!(
                        "YAW_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_yaw.kp, pid_yaw.ki, pid_yaw.kd
                    )
                    .as_bytes(),
                );
            } else if drone.current_mode == States::FullControl
                || drone.current_mode == States::RawSensing
            {
                send_bytes_serialized(
                    format!(
                        "PITCH_ROLL_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_pitch.kp, pid_pitch.ki, pid_pitch.kd
                    )
                    .as_bytes(),
                );
            } else if drone.current_mode == States::HeightControl {
                send_bytes_serialized(
                    format!(
                        "PITCH_ROLL_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_height.kp, pid_height.ki, pid_height.kd
                    )
                    .as_bytes(),
                );
            }

            send_bytes_serialized("\n".as_bytes());
        }

        // Maintain 100Hz loop rate
        wait_for_next_tick();
    }
    unreachable!();
}
