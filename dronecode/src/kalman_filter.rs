use tudelft_quadrupel::fixed::types::extra::U34;
use tudelft_quadrupel::fixed::FixedI64;

/// Fixed-point number type with 34 fractional bits
pub type I64F34 = FixedI64<U34>;

/// Kalman Filter implementation for sensor data estimation
/// Combines gyroscope and accelerometer data to estimate angle
#[derive(Debug, Clone, Copy)]
pub struct KalmanFilter {
    // Process noise covariance parameters
    pub angle_noise: I64F34,       // Noise in angle estimation
    pub bias_noise: I64F34,        // Noise in gyro bias estimation
    pub measurement_noise: I64F34, // Noise in measurement

    // State variables
    pub angle: I64F34, // Current angle estimate
    pub bias: I64F34,  // Gyroscope bias estimate
    pub rate: I64F34,  // Angular rate

    // Error covariance matrix [P]
    pub error_covariance: [[I64F34; 2]; 2],
}

impl KalmanFilter {
    // initialize Kalman Filter
    pub fn new() -> Self {
        KalmanFilter {
            angle_noise: I64F34::from_num(0.001),
            bias_noise: I64F34::from_num(0.001),
            measurement_noise: I64F34::from_num(0.001),
            angle: I64F34::from_num(0.),
            bias: I64F34::from_num(0.),
            rate: I64F34::from_num(0.),
            // Initialize covariance matrix with moderate uncertainty
            error_covariance: [
                [I64F34::from_num(0.1), I64F34::from_num(0.)],
                [I64F34::from_num(0.), I64F34::from_num(0.1)],
            ],
        }
    }

    /// Updates the Kalman Filter with new measurements
    /// Returns the filtered angle estimate
    pub fn update(&mut self, new_angle: I64F34, new_rate: I64F34, delta: I64F34) -> I64F34 {
        // Step 1: Predict state
        self.rate = new_rate - self.bias;
        self.angle += delta * self.rate;

        // Step 2: Predict error covariance
        self.error_covariance[0][0] += delta
            * (delta * self.error_covariance[1][1]
                - self.error_covariance[0][1]
                - self.error_covariance[1][0]
                + self.angle_noise);
        self.error_covariance[0][1] -= delta * self.error_covariance[1][1];
        self.error_covariance[1][0] -= delta * self.error_covariance[1][1];
        self.error_covariance[1][1] += self.bias_noise * delta;

        // Step 3: Calculate covariance
        let estimate_error = self.error_covariance[0][0] + self.measurement_noise;

        // Step 4: Compute Kalman gain
        let mut kalman_gain: [I64F34; 2] = [I64F34::from_num(0.0); 2];
        kalman_gain[0] = self.error_covariance[0][0] / estimate_error;
        kalman_gain[1] = self.error_covariance[1][0] / estimate_error;

        // Step 5: Calculate angle difference
        let angle_diff = new_angle - self.angle;

        // Step 6: Update state estimate
        self.angle += kalman_gain[0] * angle_diff;
        self.bias += kalman_gain[1] * angle_diff;

        // Step 7: Update error covariance
        let temp_00 = self.error_covariance[0][0];
        let temp_01 = self.error_covariance[0][1];

        self.error_covariance[0][0] -= kalman_gain[0] * temp_00;
        self.error_covariance[0][1] -= kalman_gain[0] * temp_01;
        self.error_covariance[1][0] -= kalman_gain[1] * temp_00;
        self.error_covariance[1][1] -= kalman_gain[1] * temp_01;

        self.angle // Return the filtered angle estimate
    }
}
