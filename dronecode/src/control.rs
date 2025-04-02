use crate::comms;
use crate::comms::{send_bytes_serialized, Message};
use crate::constant::*;
use crate::fsm::{DroneMode, Joystick, States};
use crate::pid::{I64F34, PID};
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::format;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::{get_motors, set_motor_max};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};

pub fn control_loop() -> ! {
    set_tick_frequency(100);
    set_motor_max(500);
    let mut last = Instant::now();
    let mut drone = DroneMode::new(); //start drone in safe mode
    let mut message = Message::new();
    let mut joystick = Joystick::new();
    let mut pid_yaw = PID::new(5, 0, 0);
    let mut pid_pitch = PID::new(76, 2,544);
    let mut pid_roll = PID::new(76, 2, 544);
    let mut pid_height = PID::new(1, 0, 5);
    let mut pid_yaw_raw = PID::new(10, 0, 0);
    let mut pid_pitch_raw = PID::new(70, 1,180);
    let mut pid_roll_raw: PID = PID::new(70, 1, 180);
    let mut flag = false;
    let mut low_battery_counter = 0; // Counter for low battery occurrences

    for i in 0.. {
        let bat = read_battery();
        drone.bat = bat;

        if bat <= 1050 && bat >= 400 {
            low_battery_counter += 1;

            if low_battery_counter >= 10 {
                // Only trigger panic if low voltage persists for 100ms
                // send_bytes_serialized("Battery voltage is too low, cannot operate drone {} \n".to_string().as_bytes());
                // send_bytes_serialized(format!("BAT {bat}\n").as_bytes());
                drone.handle_panic_mode(&message);
                continue;
            }
        } else {
            low_battery_counter = 0; // Reset counter if voltage recovers
        }

        let _ = Blue.toggle();
        // let now = Instant::now();
        // let dt = now.duration_since(last);
        // last = now;
        let now = Instant::now();
        let dt = now.duration_since(last).as_millis().clamp(1, 100) as f32;
        last = now;
        drone.last_dtt = dt;

        drone.ack += 1;

        let quaternion = block!(read_dmp_bytes()).unwrap();
        let ypr = YawPitchRoll::from(quaternion);
        let (accel, _) = read_raw().unwrap();
        let pres = read_pressure();
        let state = drone.current_mode;
        let current_yaw_rate = I64F34::from_num(drone.get_yaw_rate(&ypr) * 10000.0); //multiply with scale to get it in range -20/20
        let desired_yaw_rate = I64F34::from_num(drone.joystick_yprl.yaw / 10); //scale yaw values from -200/200 -> -20/20
        let yaw_error = desired_yaw_rate - current_yaw_rate;

        //check for input message (joystick/keyboard) and change the state
        if let Some(m) = comms::check_for_input() {
            if m.command != ACKNOWLEDGE_MESSAGE {
                // send_bytes_serialized(
                //     format!(
                //         "\nReceived command: {}\tReceived value: {}\n",
                //         m.command, m.value
                //     )
                //     .as_bytes(),
                // );
            } else {
                send_bytes_serialized("\nACKNOWLEDGEMENT_RECEIVED\n".as_bytes());
            }

            if m.command == LIFT_NEUTRAL {
                send_bytes_serialized("\nACK_LIFT_NEUTRAL\n".as_bytes());
            } else if m.command == NEUTRAL {
                send_bytes_serialized("\nACK_NEUTRAL\n".as_bytes());
            } else if m.command == EXIT {
                send_bytes_serialized("\nACK_EXIT\n".as_bytes());
            } else if m.command == NO_JOYSTICK_CONNECTED {
                joystick.set_joystick_value(&Message {
                    command: LIFT_UP,
                    value: 400,
                });
                joystick.set_joystick_value(&Message {
                    command: PITCH_UP,
                    value: 400,
                });
            }

            message = m;
            joystick.set_joystick_value(&message); //store joystick value for future
            drone.ack = 0;
            flag = false;
        }

        drone.process_input(
            &message,
            &joystick,
            &ypr,
            &mut pid_yaw,
            &mut pid_pitch,
            &mut pid_roll,
            &mut pid_height,
            &mut pid_yaw_raw,
            &mut pid_pitch_raw,
            &mut pid_roll_raw,
        ); //change the state based on input
        drone.last_yaw = ypr.yaw;

        if message.command > 9 && message.command < 26
            || message.command == 27
            || message.command >= 32
        {
            message.command = 9; //setting keyboard inputs back to neutral after it is processed
        }

        // set drone to panic mode if no acknowledge message from runner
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

        if i % 100 == 0 {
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

            if drone.current_mode == States::FullControl
                || drone.current_mode == States::YawControl
                || drone.current_mode == States::Calibration || drone.current_mode == States::HeightControl
                || drone.current_mode == States::RawSensing || drone.current_mode==States::ReadLogs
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

            if drone.current_mode == States::YawControl {
                send_bytes_serialized(
                    format!(
                        "YAW_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_yaw.kp, pid_yaw.ki, pid_yaw.kd
                    )
                    .as_bytes(),
                );
            } else if drone.current_mode == States::FullControl  {
                send_bytes_serialized(
                    format!(
                        "PITCH_ROLL_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_pitch.kp, pid_pitch.ki, pid_pitch.kd
                    )
                    .as_bytes(),
                );
            } 
            else if drone.current_mode == States::RawSensing {
                send_bytes_serialized(
                    format!(
                        "PITCH_ROLL_PID kp={:?} ki={:?} kd={:?}\n",
                        pid_pitch_raw.kp, pid_pitch_raw.ki, pid_pitch_raw.kd
                    )
                    .as_bytes(),
                );
            }
            else if drone.current_mode == States::HeightControl {
                send_bytes_serialized(format!("kp: {:?}\t", pid_height.kp).as_bytes());
                send_bytes_serialized(format!("ki: {:?}\t", pid_height.ki).as_bytes());
                send_bytes_serialized(format!("kd: {:?}\t", pid_height.kd).as_bytes());
            }

            send_bytes_serialized("\n".as_bytes());
        }

        // wait until the timer interrupt goes off again
        // based on the frequency set above
        wait_for_next_tick();
    }
    unreachable!();
}
