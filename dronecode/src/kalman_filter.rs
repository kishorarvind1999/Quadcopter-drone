// use tudelft_quadrupel::fixed::FixedI32;
// use tudelft_quadrupel::fixed::types::extra::U6;

// pub type f32 = FixedI32<U6>;


#[derive(Debug, Clone, Copy)]
pub struct KalmanFilter {
    pub angle_noise: f32,
    pub bias_noise: f32,
    pub measurement_noise: f32,

    pub angle: f32,
    pub bias: f32,
    pub rate: f32,

    pub error_covariance: [[f32; 2]; 2],
}

impl KalmanFilter {
    // initialize Kalman Filter
    pub fn new() -> Self {
        KalmanFilter {
            angle_noise: 0.001,
            bias_noise: 0.001,
            measurement_noise: 0.001,
            angle: 0.,
            bias: 0.,
            rate: 0.,
            error_covariance: [[0.1,0.], [0.,0.1]],
        }
    }

    pub fn set_angle(&mut self, angle: f32) {
        self.angle = angle;
    }

    pub fn set_bias(&mut self, bias: f32) {
        self.bias = bias;
    }

    pub fn set_rate(&mut self, rate: f32) {
        self.rate = rate;
    }

    pub fn update(&mut self, new_angle: f32, new_rate: f32, delta: f32) -> f32 {
        // Step 1
        self.rate = new_rate - self.bias;
        self.angle += delta * self.rate;

        // Step 2
        self.error_covariance[0][0] += delta * (delta * self.error_covariance[1][1] - self.error_covariance[0][1] - self.error_covariance[1][0] + self.angle_noise);
        self.error_covariance[0][1] -= delta * self.error_covariance[1][1];
        self.error_covariance[1][0] -= delta * self.error_covariance[1][1];
        self.error_covariance[1][1] += self.bias_noise * delta;

        // Step 3
        let estimate_error = self.error_covariance[0][0] + self.measurement_noise;

        // Step 4
        let mut kalman_gain: [f32; 2] = [0.0; 2];
        kalman_gain[0] = self.error_covariance[0][0] / estimate_error;
        kalman_gain[1] = self.error_covariance[1][0] / estimate_error;

        // Step 5
        let angle_diff = new_angle - self.angle;

        // Step 6
        self.angle += kalman_gain[0] * angle_diff;
        self.bias += kalman_gain[1] * angle_diff;

        // Step 7
        let temp_00 = self.error_covariance[0][0];
        let temp_01 = self.error_covariance[0][1];

        self.error_covariance[0][0] -= kalman_gain[0] * temp_00;
        self.error_covariance[0][1] -= kalman_gain[0] * temp_01;
        self.error_covariance[1][0] -= kalman_gain[1] * temp_00;
        self.error_covariance[1][1] -= kalman_gain[1] * temp_01;

        return self.angle;
    }
}
