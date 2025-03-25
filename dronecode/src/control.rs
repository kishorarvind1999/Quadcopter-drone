use crate::comms;
use crate::comms::Message;
use crate::fsm::{DroneMode, Joystick, StateError, States, ACKNOWLEDGE_MESSAGE, LIFT_NEUTRAL, NEUTRAL, YAW_CONTROLLED_MODE, EXIT};
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::fmt::format;
use alloc::format;
use alloc::string::ToString;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::{get_motors, set_motor_max};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use tudelft_quadrupel::uart::send_bytes;
use crate::pid::PID;


pub fn control_loop() -> ! {
    set_tick_frequency(100);
    set_motor_max(500);
    let mut last = Instant::now();

    let mut drone = DroneMode::new(); //start drone in safe mode
    let mut message = Message::new();
    let mut joystick = Joystick::new();
    let mut pid_yaw = PID::new(10.0, 0.0, 0.0);
    let mut pid_full = PID::new(17.0, 6.0, 6.0);
    let mut pid_height = PID::new(1.0, 1.0, 1.0);
    let mut flag = false;


    let mut low_battery_counter = 0; // Counter for low battery occurrences

    //wait 1s before sending messages over uart
    for i in 0.. {
        let bat = read_battery();

        if bat <= 1100 && bat >= 100 {
            low_battery_counter += 1;

            if low_battery_counter >= 10 { // Only trigger panic if low voltage persists for 100ms
                // send_bytes("Battery voltage is too low, cannot operate drone {} \n".to_string().as_bytes());
                send_bytes(format!("BAT {bat}\n").as_bytes());

                if drone.current_mode != States::Safe {
                    drone.handle_panic_mode(&message);
                }
                continue;
            }
        } else {
            low_battery_counter = 0; // Reset counter if voltage recovers

        }

        let _ = Blue.toggle();
        let now = Instant::now();
        let dt = now.duration_since(last);
        last = now;
        drone.ack += 1;

        let motors = get_motors();
        let quaternion = block!(read_dmp_bytes()).unwrap();
        let ypr = YawPitchRoll::from(quaternion);
        let (accel, _) = read_raw().unwrap();
        let pres = read_pressure();
        let state = drone.current_mode;
        // let current_yaw_rate = drone.get_yaw_rate(&ypr) * 10000.0;
        // let desired_yaw_rate = drone.joystick_yprl.yaw / 10;
        // let yaw_error = desired_yaw_rate - current_yaw_rate as i16;

        //check for input message (joystick/keyboard) and change the state
        if let Some(m) = comms::check_for_input() {
            if m.command != ACKNOWLEDGE_MESSAGE {
                send_bytes(format!("\nReceived command: {}\tReceived value: {}\n", m.command, m.value).as_bytes());
            }
            else {
                send_bytes("\nACKNOWLEDGEMENT_RECEIVED\n".as_bytes());
            }

            if m.command == LIFT_NEUTRAL {
                send_bytes("\nACK_LIFT_NEUTRAL\n".as_bytes());
            } else if m.command == NEUTRAL {
                send_bytes("\nACK_NEUTRAL\n".as_bytes());
            } else if m.command == EXIT {
                send_bytes("\nACK_EXIT\n".as_bytes());
            }

            message = m;
            drone.ack = 0;
            flag = false;
        }

        joystick.set_joystick_value(&message); //store joystick value for future
        drone.process_input(&message, &joystick, &ypr, &mut pid_yaw, &mut pid_full, &mut pid_height); //change the state based on input

        if message.command > 9 && message.command < 26 || message.command == 27 || message.command >= 32 {
            message.command = 9; //setting keyboard inputs back to neutral after it is processed
        }

        // set drone to panic mode if no acknowledge message from runner
        if drone.ack > 50 && !flag {
            send_bytes(format!("Ack is {}. This means we had lost connection between board and runner.", drone.ack).as_bytes());
            flag = true;
            drone.handle_panic_mode(&message);
        }

        if i % 100 == 0 {
            // send_bytes(format!("DTT: {:?}ms\n", dt.as_millis()).as_bytes());
            send_bytes(format!("MTR: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
            send_bytes(format!("YPR {} {} {}\n", ypr.yaw, ypr.pitch, ypr.roll).as_bytes());
            send_bytes(format!("ACC {} {} {}\n", accel.x, accel.y, accel.z).as_bytes());
            send_bytes(format!("BAT {bat}\n").as_bytes());
            send_bytes(format!("BAR {pres}\n").as_bytes());
            if drone.current_mode == States::Manual {
                send_bytes(format!("Keyboard yprl values: Y {}, P {}, R {}, L {}\n", drone.keyboard_trim_yprl.yaw, drone.keyboard_trim_yprl.pitch, drone.keyboard_trim_yprl.roll, drone.keyboard_trim_yprl.lift).as_bytes());
            }

            if drone.current_mode == States::FullControl || drone.current_mode == States::YawControl || drone.current_mode == States::Calibration || drone.current_mode == States::HeightControl {
                // send_bytes(format!("Yaw error: {}\n",yaw_error).as_bytes());
                send_bytes(format!("Pitch error: {}\n",drone.ypr_setpoint.pitch - ypr.pitch).as_bytes());
                send_bytes(format!("Roll error: {}\n",drone.ypr_setpoint.roll - ypr.roll).as_bytes());
            }
            send_bytes(format!("State: {:?}\n", state).as_bytes());

            if drone.current_mode == States::YawControl {
                send_bytes(format!("kp: {:?}\t", pid_yaw.kp).as_bytes());
                send_bytes(format!("ki: {:?}\t", pid_yaw.ki).as_bytes());
                send_bytes(format!("kd: {:?}\t", pid_yaw.kd).as_bytes());
            }
            else if drone.current_mode == States::FullControl {
                send_bytes(format!("kp: {:?}\t", pid_full.kp).as_bytes());
                send_bytes(format!("ki: {:?}\t", pid_full.ki).as_bytes());
                send_bytes(format!("kd: {:?}\t", pid_full.kd).as_bytes());
            }
            else if drone.current_mode == States::HeightControl {
                send_bytes(format!("kp: {:?}\t", pid_height.kp).as_bytes());
                send_bytes(format!("ki: {:?}\t", pid_height.ki).as_bytes());
                send_bytes(format!("kd: {:?}\t", pid_height.kd).as_bytes());
            }

            send_bytes("\n".as_bytes());
        }

        // wait until the timer interrupt goes off again
        // based on the frequency set above
        wait_for_next_tick();
    }
    unreachable!();
}
