use crate::comms;
use crate::comms::Message;
use crate::fsm::{DroneMode, Joystick, States, ACKNOWLEDGE_MESSAGE, NEUTRAL};
use crate::yaw_pitch_roll::YawPitchRoll;
use alloc::fmt::format;
use alloc::format;
use alloc::string::ToString;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::get_motors;
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use tudelft_quadrupel::uart::send_bytes;
use crate::pid::PID;


pub fn control_loop() -> ! {
    set_tick_frequency(100);
    let mut last = Instant::now();

    let mut drone = DroneMode::new(); //start drone in safe mode
    let mut message = Message::new();
    let mut joystick = Joystick::new();
    let mut pid = PID::new(1.0, 1.0,1.0);
    let mut flag = false;

    // let mut ack = 0;

    for _ in 0..100 {
        wait_for_next_tick();
    }
    
    for i in 0.. {
        let bat = read_battery();

        // if bat < 1100 {
        //     send_bytes("Battery voltage is too low, cannot operate drone\n".to_string().as_bytes());
        //     if drone.current_mode != States::Safe {
        //         drone.handle_panic_mode(&message); 
        //     }
        //     continue
        // }

        let _ = Blue.toggle();
        let now = Instant::now();
        let dt = now.duration_since(last);
        last = now;
        drone.ack += 1;
        // if message.command == ACKNOWLEDGE_MESSAGE { 
        //     ack = 0; 
        //     send_bytes("acck received".to_string().as_bytes());
        // }

        let motors = get_motors();
        let quaternion = block!(read_dmp_bytes()).unwrap();
        let ypr = YawPitchRoll::from(quaternion);
        let (accel, _) = read_raw().unwrap();
        let pres = read_pressure();
        let state = drone.current_mode;

        //check for input message (joystick/keyboard) and change the state
        if let Some(m) = comms::check_for_input() {
            send_bytes(format!("\nReceived command: {}\tReceived value: {}\n", m.command, m.value).as_bytes());
            message = m;
            // send_bytes(format!("ACK correct {}\n",message.command).as_bytes());
            drone.ack = 0;
        }

        joystick.set_joystick_value(&message); //store joystick value for future
        drone.process_input(&message, &joystick, &ypr, &mut pid); //change the state based on input

        // If we do not have the seond part it means that joystick command will be lost when using the UI ...
        if message.command > 9 && ![26, 27, 28, 29, 30, 31].contains(&message.command) {
            message.command = 9; //setting keyboard inputs back to neutral after it is processed
        }

        //set drone to panic mode if no acknowledge message from runner

        // if drone.ack > 60 { 
        //     send_bytes(format!("ack {}", drone.ack).as_bytes());

        //     drone.handle_panic_mode(&message); 
        // }


        if i % 100 == 0 {
            send_bytes(format!("DTT: {:?}ms\n", dt.as_millis()).as_bytes());
            send_bytes(format!("MTR: {} {} {} {}\n", motors[0], motors[1], motors[2], motors[3]).as_bytes());
            send_bytes(format!("YPR {} {} {}\n", ypr.yaw, ypr.pitch, ypr.roll).as_bytes());
            send_bytes(format!("ACC {} {} {}\n", accel.x, accel.y, accel.z).as_bytes());
            send_bytes(format!("BAT {bat}\n").as_bytes());
            send_bytes(format!("BAR {pres}\n").as_bytes());
            send_bytes(format!("Yaw error: {}\n",drone.ypr_setpoint.yaw - ypr.yaw).as_bytes());
            send_bytes(format!("State: {:?}\n", state).as_bytes());
            send_bytes("\n".as_bytes());
        }

        // wait until the timer interrupt goes off again
        // based on the frequency set above
        wait_for_next_tick();
    }
    unreachable!();
}
