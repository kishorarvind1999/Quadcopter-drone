use tudelft_quadrupel::mpu::structs::Quaternion;
use crate::pid::I64F34;

/// This struct holds the yaw, pitch, and roll that the drone thinks it is in.
/// The struct is currently implemented using `f32`, you may want to change this to use fixed point arithmetic.
#[derive(Debug, Copy, Clone)]
pub struct YawPitchRoll {
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
}

impl From<Quaternion> for YawPitchRoll {
    /// Creates a YawPitchRoll from a Quaternion
    fn from(q: Quaternion) -> Self {
        let Quaternion { w, x, y, z } = q;
        let w: f32 = w.to_num();
        let x: f32 = x.to_num();
        let y: f32 = y.to_num();
        let z: f32 = z.to_num();

        let gx = 2.0 * (x * z - w * y);
        let gy = 2.0 * (w * x + y * z);
        let gz = w * w - x * x - y * y + z * z;

        // yaw: (about Z axis)
        let yaw =
            micromath::F32Ext::atan2(2.0 * x * y - 2.0 * w * z, 2.0 * w * w + 2.0 * x * x - 1.0);

        // pitch: (nose up/down, about Y axis)
        let pitch = micromath::F32Ext::atan2(gx, micromath::F32Ext::sqrt(gy * gy + gz * gz));

        // roll: (tilt left/right, about X axis)
        let roll = micromath::F32Ext::atan2(gy, gz);

        //convert to fixedpoint
        // let yaw = I64F34::from_num(yaw);
        // let pitch = I64F34::from_num(pitch);
        // let roll = I64F34::from_num(roll);

        Self { yaw, pitch, roll }
    }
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
