use crate::pid::I64F34;
use tudelft_quadrupel::mpu::structs::Quaternion;

// Mathematical constants for angle calculations
// pub const PI: I64F34 = I64F34::unwrapped_from_str("3.1415");
pub const ARCTAN_CONSTANT_1: I64F34 = I64F34::unwrapped_from_str("0.273"); // Coefficient for atan approximation
pub const ARCTAN_CONSTANT_2: I64F34 = I64F34::unwrapped_from_str("1.0584"); // Coefficient for atan approximation
pub const PI_BY_TWO: I64F34 = I64F34::unwrapped_from_str("1.5707"); // π/2 (90 degrees in radians)
pub const GYRO_SCALE: I64F34 = I64F34::unwrapped_from_str("16.4"); // Gyroscope scaling factor
pub const DEG_TO_RAD: I64F34 = I64F34::unwrapped_from_str("0.01745"); // Degrees to radians conversion

/// This struct holds the yaw, pitch, and roll that the drone thinks it is in.
/// The struct is currently implemented using `f32`, you may want to change this to use fixed point arithmetic.
#[derive(Debug, Copy, Clone)]
pub struct YawPitchRoll {
    pub yaw: I64F34,
    pub pitch: I64F34,
    pub roll: I64F34,
}

impl From<Quaternion> for YawPitchRoll {
    /// Converts quaternion orientation to (yaw, pitch, roll)
    /// Uses fixed-point arithmetic for calculations
    fn from(q: Quaternion) -> Self {
        let Quaternion { w, x, y, z } = q;
        let w = I64F34::from_num(w);
        let x = I64F34::from_num(x);
        let y = I64F34::from_num(y);
        let z = I64F34::from_num(z);

        // Calculate gravity vector components
        let gx = 2 * ((x * z) - (w * y));
        let gy = 2 * ((w * x) + (y * z));
        let gz = (w * w) - (x * x) - (y * y) + (z * z);

        // Calculate each (yaw, pitch, roll) angle using approximate atan2
        let yaw = angle_calc(
            2 * x * y - 2 * w * z,
            2 * w * w + 2 * x * x - I64F34::from_num(1),
            I64F34::from_num(0),
        );
        let pitch = angle_calc(gx, (gy * gy + gz * gz).sqrt(), I64F34::from_num(0));
        let roll = angle_calc(gy, gz, I64F34::from_num(0));

        Self { yaw, pitch, roll }
    }
}

/// Calculates angle using approximate atan2 function
pub fn angle_calc(x: I64F34, y: I64F34, z: I64F34) -> I64F34 {
    let denominator = y.hypot(z);
    let mut angle = I64F34::ZERO;
    if x.abs() <= denominator {
        angle = approximator(x, denominator);
    } else if x > I64F34::ZERO {
        angle = PI_BY_TWO - approximator(denominator, x);
    } else {
        angle = -PI_BY_TWO - approximator(denominator, x);
    }
    angle
}

/// Fast approximation of atan(x/y) using polynomial
pub fn approximator(x: I64F34, y: I64F34) -> I64F34 {
    let value = x / y;
    value * (ARCTAN_CONSTANT_2 - ARCTAN_CONSTANT_1 * value.abs())
}

/// Represents control inputs from joystick/keyboard
#[derive(Debug)]
pub struct YawPitchRollLift {
    pub yaw: i16,   // Yaw control input (-400 to 400)
    pub pitch: i16, // Pitch control input (-400 to 400)
    pub roll: i16,  // Roll control input (-400 to 400)
    pub lift: i16,  // Throttle control input (0 to 400)
}
