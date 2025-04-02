use crate::pid::I64F34;
use tudelft_quadrupel::mpu::structs::Quaternion;

pub const ARCTAN_CONSTANT_1: I64F34 = I64F34::unwrapped_from_str("0.273");
pub const ARCTAN_CONSTANT_2: I64F34 = I64F34::unwrapped_from_str("1.0584");
pub const PI_BY_TWO: I64F34 = I64F34::unwrapped_from_str("1.5707");
pub const PI: I64F34 = I64F34::unwrapped_from_str("3.1415");
pub const GYRO_SCALE: I64F34 = I64F34::unwrapped_from_str("16.4");
pub const DEG_TO_RAD: I64F34 = I64F34::unwrapped_from_str("0.01745");

/// This struct holds the yaw, pitch, and roll that the drone thinks it is in.
/// The struct is currently implemented using `f32`, you may want to change this to use fixed point arithmetic.
#[derive(Debug, Copy, Clone)]
pub struct YawPitchRoll {
    pub yaw: I64F34,
    pub pitch: I64F34,
    pub roll: I64F34,
    // pub yaw: f32,
    // pub pitch: f32,
    // pub roll: f32,
}

impl From<Quaternion> for YawPitchRoll {
    /// Creates a YawPitchRoll from a Quaternion
    fn from(q: Quaternion) -> Self {
        // let Quaternion { w, x, y, z } = q;
        // let w: f32 = w.to_num();
        // let x: f32 = x.to_num();
        // let y: f32 = y.to_num();
        // let z: f32 = z.to_num();
        //
        // let gx = 2.0 * (x * z - w * y);
        // let gy = 2.0 * (w * x + y * z);
        // let gz = w * w - x * x - y * y + z * z;
        //
        // // yaw: (about Z axis)
        // let yaw =
        //     micromath::F32Ext::atan2(2.0 * x * y - 2.0 * w * z, 2.0 * w * w + 2.0 * x * x - 1.0);
        //
        // // pitch: (nose up/down, about Y axis)
        // let pitch = micromath::F32Ext::atan2(gx, micromath::F32Ext::sqrt(gy * gy + gz * gz));
        //
        // // roll: (tilt left/right, about X axis)
        // let roll = micromath::F32Ext::atan2(gy, gz);
        //
        // Self { yaw, pitch, roll }

        let Quaternion { w, x, y, z } = q;
        let w = I64F34::from_num(w);
        let x = I64F34::from_num(x);
        let y = I64F34::from_num(y);
        let z = I64F34::from_num(z);

        let gx = 2 * ((x * z) - (w * y));
        let gy = 2 * ((w * x) + (y * z));
        let gz = (w * w) - (x * x) - (y * y) + (z * z);

        let yaw = angle_calc(2 * x * y - 2 * w * z, 2 * w * w + 2 * x * x - I64F34::from_num(1), I64F34::from_num(0));
        let pitch = angle_calc(gx, (gy * gy + gz * gz).sqrt(), I64F34::from_num(0));
        let roll = angle_calc(gy, gz, I64F34::from_num(0));

        Self { yaw, pitch, roll }
    }
}

pub fn angle_calc(x: I64F34, y: I64F34, z: I64F34) -> I64F34 {
    let denominator = y.hypot(z);
    // let mut angle = I64F34::ZERO;
    // if x.abs() <= denominator {
    //     angle = approximator(x, denominator);
    // } else if x > I64F34::ZERO {
    //     angle = PI_BY_TWO - approximator(denominator, x);
    // } else {
    //     angle = -PI_BY_TWO - approximator(denominator, x);
    // }
    // angle
    atan2_approx(x, denominator)

}

pub fn approximator(x: I64F34, y: I64F34) -> I64F34 {
    let value = x / y;
    value * (ARCTAN_CONSTANT_2 - ARCTAN_CONSTANT_1 * value.abs())
}

pub fn atan2_approx(y: I64F34, x: I64F34) -> I64F34 {
    let abs_y = y.abs() + I64F34::from_num(1e-10); // Prevent division by zero
    let r = (x.abs() - abs_y) / (x.abs() + abs_y);
    let angle = I64F34::from_num(0.1963) * r * r - I64F34::from_num(0.9817) * r + PI_BY_TWO;
    if x < I64F34::ZERO {
        if y < I64F34::ZERO {
            return angle - PI;
        } else {
            return PI - angle;
        }
    }
    if y < I64F34::ZERO {
        return -angle;
    }
    angle
}


//used for joystick and keyboard values
#[derive(Debug)]
pub struct YawPitchRollLift {
    pub yaw: i16,
    pub pitch: i16,
    pub roll: i16,
    pub lift: i16,
}
impl YawPitchRollLift {
    pub fn new() -> YawPitchRollLift {
        YawPitchRollLift {
            yaw: 0,
            pitch: 0,
            roll: 0,
            lift: 0,
        }
    }
}
