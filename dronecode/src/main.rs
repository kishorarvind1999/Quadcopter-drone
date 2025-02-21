#![no_std]
#![no_main]
#![feature(alloc_error_handler)]

extern crate alloc;

use crate::control::control_loop;
use alloc::format;
use core::alloc::Layout;
use core::mem::MaybeUninit;
use core::panic::PanicInfo;
use core::ptr::addr_of_mut;
use serde::{Deserialize, Serialize};
use tudelft_quadrupel::initialize::initialize;
use tudelft_quadrupel::led::Led::{Green, Red, Yellow};
use tudelft_quadrupel::motor::set_motors;
use tudelft_quadrupel::time::assembly_delay;
use tudelft_quadrupel::uart::send_bytes;
use tudelft_quadrupel::{entry, uart};

mod comms;
mod control;
mod yaw_pitch_roll;

/// The heap size of your drone code in bytes.
/// Note: there are 8192 bytes of RAM available.
const HEAP_SIZE: usize = 4096;





#[derive(Debug)]
pub enum StateError {
    ModeError,
}


#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default, PartialEq)]
pub enum States {
    #[default]
    Safe,
    Panic,
    Manual,
    Calibration,
    YawControl,
    FullControl,
    HeightControl,
}

pub struct DroneMode {
    pub(crate) current_mode: States,
}

impl DroneMode {
    pub fn check(input: u8) -> Result<Self, StateError> {
        match input {
            0 => Ok(DroneMode {
                current_mode: States::Safe,
            }),
            1 => Ok(DroneMode {
                current_mode: States::Panic,
            }),
            2 => Ok(DroneMode {
                current_mode: States::Manual,
            }),
            3 => Ok(DroneMode {
                current_mode: States::Calibration,
            }),
            4 => Ok(DroneMode {
                current_mode: States::YawControl,
            }),
            5 => Ok(DroneMode {
                current_mode: States::FullControl,
            }),
            6 => Ok(DroneMode {
                current_mode: States::HeightControl,
            }),
            _ => Err(StateError::ModeError),
        }
    }

    pub fn new() -> Self {
        //start in safe mode
        DroneMode {
            current_mode: States::Safe,
        }
    }

    pub fn handle_safe_mode(&self) {
        if self.current_mode == States::Safe {
            // Green led for safe mode. Todo: this is only for testing, remove later
            Green.toggle();
            set_motors([0, 0, 0, 0]);
            send_bytes(b"In safe mode\n");
        }
    }
        pub fn handle_panic_mode(&mut self) {
            if self.current_mode == States::Panic {
                send_bytes(b"Entering Panic Mode\n");
    
                // Todo: put in correct values
                // set_motors([100, 100, 100, 100]);
                set_motors([0, 0, 0, 0]);
                // Blink red LED during panic mode
                for _ in 0..5 {
                    Red.toggle();
                    assembly_delay(1_000_000);
                }
                // Stop motors and enter Safe Mode
                send_bytes(b"Switching to Safe Mode.\n");
    
                self.current_mode = States::Safe;
                self.handle_safe_mode();
            }
        }
    // Mode transitions 
    pub fn set_mode(&mut self, new_mode: States) {
        match new_mode {
            States::Safe => {
                self.current_mode = States::Safe;
                self.handle_safe_mode();
            }
            States::Panic => {
                self.current_mode = States::Panic;
                self.handle_panic_mode();
            }

            // Todo: update this as we add all other modes
            _ => {
                if self.current_mode == States::Safe || self.current_mode == States::Panic {
                    send_bytes(b"Switching to x mode...\n");
                    self.current_mode = new_mode;
                } else {
                    send_bytes(b"Mode change not allowed.\n");
                }
            }
        }
    }
    
}


#[entry]
fn main() -> ! {
    {
        static mut HEAP_MEMORY: [MaybeUninit<u8>; HEAP_SIZE] = [MaybeUninit::uninit(); HEAP_SIZE];

        // SAFETY: HEAP_MEMORY is a local static. That means, that at
        // the end of the surrounding block scope (not the main function, the local scope)
        // it is impossible to use HEAP_MEMORY *except* through this mutable reference
        // created here. Since that means that there's only one reference to HEAP_MEMORY,
        // this is safe.
        //
        // As soon as the first driver (led driver) is initialized, the yellow led turns on.
        // That's also the last thing that's turned off. If the yellow led stays on and your
        // program doesn't run, you know that the boot procedure has failed.
        unsafe {
            initialize(addr_of_mut!(HEAP_MEMORY), true);
        }
    }
    // To always start with safe mode
    let mut drone = DroneMode::new();
    drone.handle_safe_mode();
    // Todo: this tis to test remove later, take input for mode and set that here
    drone.set_mode(States::Panic);
    control_loop()
}

#[inline(never)]
#[cfg(not(test))]
#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    // On panic:
    // * try and write the panic message on UART
    // * blink the red light
    set_motors([0, 0, 0, 0]);

    if uart::is_initialized() {
        let msg = format!("{info}\n");
        send_bytes(msg.as_bytes());
    }

    // Start blinking red
    loop {
        let _ = Red.toggle();
        assembly_delay(1_000_000)
    }
}

#[alloc_error_handler]
fn alloc_error(layout: Layout) -> ! {
    // When an allocation error happens, we panic.
    // However, we do not want to have UART initialized, since
    // the panic handler uses the allocator to print a message over
    // UART. However, if UART is not initialized, it won't attempt
    // to allocate the message.
    //
    // instead, to signal this, we turn the green light on too
    // (together with blinking red of the panic)
    Green.on();

    // Safety: after this we panic and go into an infinite loop
    unsafe { uart::uninitialize() };

    panic!("out of memory: {layout:?}");
}
