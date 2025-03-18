import re
import matplotlib.pyplot as plt

terminal_data_roll = """
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 10.8910885, rate: 11.0, error_covaria
nce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 23.762375, rate: 24.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -16.831682, rate: -17.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw M
ode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 7.9207916, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { 
angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 17.821781, rate: 18.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measuremen
t_noise: 0.0, angle: 0.0, bias: 9.90099, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
DTT: 10ms
ACC -866 288 14792
BAT 0

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measure
ment_noise: 0.0, angle: 0.0, bias: 5.9405937, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 6.
9306927, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 6.9306927, rate: 7.0, error_covari
ance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 7.9207916, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990107
7]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 7.9207916, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode

roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 6.9306927, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 14.851484, rate: 15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_n
oise: 0.0, angle: 0.0, bias: 16.831682, rate: 17.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 1.9801979, rate:
 2.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -80.19801, rate: -81.0, error_covarianc
e: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 6.9306927, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 11.881187, rate: 12.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, d
t  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 6.9306927, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, b
ias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -119.80197, rate: -121.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_
noise: 0.0, angle: 0.0, bias: -918.8118, rate: -928.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -729.80194, r
ate: -737.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -169.40593, rate: -171.0, error_covarianc
e: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -352.57422, rate: -356.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -796.13855, rate: -804.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
rol
l kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -703.0693, rate: -710.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -657.5247, rate: -664.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, mea
surement_noise: 0.0, angle: 1.0, bias: -945.6435, rate: -955.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -917
.8217, rate: -927.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -936.6336, rate: -946.0, error_co
variance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1087.0297, rate: -1098.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -2375.1484, rate: -2399.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -2832.475, rate: -2861.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilte
r { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -230.49503, rate: -233.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_
noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 550.594, rate: 556.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1
.0, bias: 206.0396, rate: 208.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 1242.5742, rate: 1255
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 1817.7227, rate: 1836.0, error_covariance: [[0.0, 0.0], [-5.9604
645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -5.0495048, rate: -5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw M
ode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -1590.1979, rate: -1606.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -545.64355, rate: -551.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, b
ias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 47.42574, rate: 48.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 0.0, bias: -473.2673, rate: -478.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1580.1979, rate:
 -1596.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -3779.2078, rate: -3817.0, error_covariance: [[0.0, 0.0], 
[-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -4516.6333, rate: -4562.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3646.2373, rate: -3683.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll k
f, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3990.6929, rate: -4031.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -4818.3164, rate: -4867.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measureme
nt_noise: 0.0, angle: -6.0, bias: -5542.9697, rate: -5599.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0
, bias: -6222.0786, rate: -6285.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -5785.4453, rate: -5844.0, error
_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
DTT: 10ms
MTR: 0 0 0 0
ACC 2904 10148 2834
BAT 0

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -6035.94
, rate: -6097.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -6312.376, rate: -6376.0, error_covariance: [[0.0,
 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -6263.96, rate: -6327.0, error_covariance: [[0.0, 0.0], [-5.9604645e
-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -7027.4253, rate: -7098.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
r
oll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -6926.435, rate: -6996.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { 
angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -5427.5244, rate: -5482.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measu
rement_noise: 0.0, angle: -2.0, bias: -6448.3164, rate: -6513.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 
-1.0, bias: -6157.326, rate: -6219.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -5432.673, rate: -5487.0, erro
r_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -4412.97, rate: -4457.0, error_covariance: [[0.0, 0.0], [-
5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: -3201.0889, rate: -3235.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -2527.9207, rate: -2555.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll k
f, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -2729.9998, rate: -2759.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -2070.6929, rate: -2093.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measure
ment_noise: 0.0, angle: -16.0, bias: -1062.7722, rate: -1075.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: 21
6.43562, rate: 217.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: 1990.6929, rate: 2009.0, error
_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: 4088.8115, rate: 4128.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 4380.0986, rate: 4422.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: 2781.188, rate: 2807.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle
_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: 1980.2969, rate: 1998.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.
0, measurement_noise: 0.0, angle: -21.0, bias: 2642.673, rate: 2667.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 -22.0, bias: 3721.98, rate: 3757.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -22.0, bias: 4413.069, rate:
 4455.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: 4768.6133, rate: 4814.0, error_covariance: [[0.0, 0.0], [
-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: 4691.3857, rate: 4736.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077
]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: 5322.0786, rate: 5373.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -24.0, bias: 4861.7817, rate: 4908.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: -24.0, bias: 2858.8118, rate: 2885.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0,
 angle: 2.0, bias: 1021.5841, rate: 1032.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -223.86137
, rate: -226.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 766.33655, rate: 774.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 1978.2177, rate: 1998.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 3337.7224, rate: 3371.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 5080.3955, rate: 5131.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_no
ise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 5789.406, rate: 5847.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_nois
e: 0.0, angle: -3.0, bias: 3236.9304, rate: 3269.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 2
003.2672, rate: 2023.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 1359.8019, rate: 1373.0, error_covariance: 
[[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 4636.138, rate: 4682.0, error_covariance: [[0.0, 0.0], [-5.960
4645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 6992.5737, rate: 7062.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mod
e
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 7948.91, rate: 8028.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { 
angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 5962.673, rate: 6022.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurem
ent_noise: 0.0, angle: -3.0, bias: 4833.96, rate: 4882.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, b
ias: 4477.5244, rate: 4522.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 4718.1187, rate: 4765.0, error_covari
ance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 3652.871, rate: 3689.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 0.43377307 -0.52780324 0.91319233
ACC 8998 2354 10708
BAT 0
BAR 102951
Yaw error: -0.43377307
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: -5.0, bias: 3437.1284, rate: 3471.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle
: -6.0, bias: 5570.8906, rate: 5626.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 5879.9995, rate: 5938.0, err
or_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: 3960.2966, rate: 3999.0, error_covariance: [[0.0, 0.0], 
[-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -11.0, bias: 3948.6135, rate: 3987.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: 5128.9106, rate: 5179.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: 6107.326, rate: 6167.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias
_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: 6488.7124, rate: 6552.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_no
ise: 0.0, angle: -17.0, bias: 4495.742, rate: 4539.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 3411.782, ra
te: 3444.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: 3638.6135, rate: 3673.0, error_covarianc
e: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: 3483.267, rate: 3516.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: 2304.0593, rate: 2325.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
ro
ll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 5.0, bias: 1347.0297, rate: 1361.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: 5.0, bias: -436.13858, rate: -440.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: 5.0, bias: -2913.3662, rate: -2942.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 5.0, bias: 
-3828.2175, rate: -3866.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 5.0, bias: -5023.267, rate: -5073.0, e
rror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 6.0, bias: -6660.9897, rate: -6727.0, error_covariance: [[0.0, 0.0], [-5.9604645
e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 7.0, bias: -8010.5933, rate: -8090.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw M
ode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 8.0, bias: -9121.584, rate: -9212.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { a
ngle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 9.0, bias: -10963.267, rate: -11072.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_nois
e: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -15118.217, rate: -15271.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 -2.0, bias: -17267.127, rate: -17440.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -63
95.8413, rate: -6460.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -3681.98, rate: -3719.0, error_covariance: 
[[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -2067.1287, rate: -2088.0, error_covariance: [[0.0, 0.0], [-5.9604645e-
8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -197.72276, rate: -200.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
rol
l kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 408.2178, rate: 412.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle
_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -954.1583, rate: -964.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, mea
surement_noise: 0.0, angle: -4.0, bias: -1857.0295, rate: -1876.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle
: -5.0, bias: -1952.9702, rate: -1973.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -8.415841, rate: -9.0, err
or_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 233.2673, rate: 235.0, error_covariance: [[0.0, 0.0], [-
5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -439.00986, rate: -444.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 1235.2474, rate: 1247.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 1654.0593, rate: 1670.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: -6.0, bias: 549.1089, rate: 554.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: -6.0, bias: -327.1287, rate: -331.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -1953.7622, rate: -
1974.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: -3793.267, rate: -3832.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: -4354.554, rate: -4399.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -11.0, bias: -3890.9897, rate: -3931.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
rol
l kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -5391.881, rate: -5447.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.
0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: -7834.257, rate: -7914.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measur
ement_noise: 0.0, angle: -15.0, bias: -7965.841, rate: -8047.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -6
616.138, rate: -6684.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 2.5334382 0.5819354 1.4578545
ACC 1018 12982 3810
BAT 0
BAR 102950
Yaw error: -2.5334382
State: FullControl

Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -3150.6929, rate: -3184.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { a
ngle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -2497.2275, rate: -2524.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noi
se: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -5088.3164, rate: -5141.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 -19.0, bias: -12311.9795, rate: -12437.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: 
-26442.969, rate: -26709.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -10.0, bias: -11030.692, rate: -11142.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: -1985.3464, rate: -2006.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 2033.4652, rate: 2053.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw M
ode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 1580.891, rate: 1596.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter
 { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -568.61383, rate: -575.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise:
 0.0, measurement_noise: 0.0, angle: -6.0, bias: -557.8217, rate: -564.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -6.0, bias: -718.2178, rate: -726.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -2175.7424, rate: -21
98.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3329.3066, rate: -3363.0, error_covariance: [[
0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3740.2969, rate: -3778.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -2464.0593, rate: -2489.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll
 kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -2817.6235, rate: -2846.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -3007.7227, rate: -3038.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measure
ment_noise: 0.0, angle: -2.0, bias: -3052.277, rate: -3083.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bi
as: -1348.2178, rate: -1362.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -2491.782, rate: -2517
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3902.673, rate: -3942.0, error_covariance: [[0.0, 0.0], [-5.96
04645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -4320.3955, rate: -4364.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3787.7224, rate: -3826.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFi
lter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -2280.792, rate: -2304.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bi
as_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -871.8811, rate: -881.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, ang
le: -4.0, bias: -2523.3662, rate: -2549.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -
8599.504, rate: -8686.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -9555.841, rate: -9652.0, error_covariance
: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -10094.355, rate: -10196.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: -12580.3955, rate: -12707.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mo
de
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: -11381.88, rate: -11498.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFil
ter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -22.0, bias: -8010.6924, rate: -8093.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0
, measurement_noise: 0.0, angle: -21.0, bias: -10503.86, rate: -10611.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0,
 angle: -19.0, bias: -8642.673, rate: -8731.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -6202.1777, rate: -
6266.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -4843.861, rate: -4894.0, error_covariance: 
[[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -3503.366, rate: -3540.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990107
7]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: -4798.5146, rate: -4848.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -13.0, bias: -4856.138, rate: -4906.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -908.7128, rate: -919.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0
.0, measurement_noise: 0.0, angle: -12.0, bias: 1457.6237, rate: 1471.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -13.0,
 bias: 3702.2769, rate: 3738.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: 3704.3562, rate: 374
0.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: 171.78217, rate: 172.0, error_covariance: [[0.0, 0.0], [-5.96
04645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: -1658.9108, rate: -1677.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] 
}
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: -1712.4751, rate: -1731.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 12ms
MTR: 0 0 0 0
YPR 1
.6758932 -0.9066448 2.3565078
ACC 11396 14348 -980
BAT 0
BAR 102953
Yaw error: -1.6758932
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -13.0, bias: 5018.1
187, rate: 5067.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: 2337.1287, rate: 2359.0, error_covariance: [[0.
0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -996.43555, rate: -1008.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 
0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -4067.7224, rate: -4110.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw 
Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: -4986.6333, rate: -5038.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -5065.148, rate: -5117.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.
0, measurement_noise: 0.0, angle: -10.0, bias: -8802.97, rate: -8892.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, 
angle: -7.0, bias: -7460.6924, rate: -7536.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -3648.0195, rate: -36
85.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -2562.9702, rate: -2589.0, error_covariance: [[
0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -2592.673, rate: -2619.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3625.4453, rate: -3662.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll 
kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3888.8115, rate: -3928.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_no
ise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -43.366333, rate: -44.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: -1.0, bias: -2598.9106, rate: -2625.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias
: -7269.2075, rate: -7342.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -11456.236, rate: -11571
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -13962.078, rate: -14102.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -8940.989, rate: -9031.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] 
}
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: -2998.1187, rate: -3029.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -2271.0889, rate: -2295.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: -2118.4158, rate: -2141.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.
0, angle: -17.0, bias: -605.2475, rate: -613.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, b
ias: -205.1485, rate: -209.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -789.3069, rate: -799.0, error_covar
iance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -1747.7227, rate: -1767.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: -3145.6433, rate: -3179.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Ra
w Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: -3164.3562, rate: -3198.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: -3738.5146, rate: -3778.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise:
 0.0, measurement_noise: 0.0, angle: -20.0, bias: -9011.881, rate: -9104.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: -19.0, bias: -3210.9897, rate: -3245.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 3862.2769, rate
: 3899.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 889.0098, rate: 896.0, error_covariance: [
[0.0, 0.
0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: -1426.8315, rate: -1443.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Ra
w Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: -642.6732, rate: -651.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt
  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 1097.9207, rate: 1107.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.
0, bias_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 137.52475, rate: 137.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurem
ent_noise: 0.0, angle: -19.0, bias: -3114.9502, rate: -3148.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -35
24.9502, rate: -3562.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 3.0, bias: -1185.4454, rate: -1197.0, err
or_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 3.0, bias: -753.7623, rate: -761.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -443.96036, rate: -448.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: 2776.8315, rate: 2805.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -2461.782, rate: -2486.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noi
se: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -9127.128, rate: -9218.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.
0, bias: -7923.168, rate: -8002.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 3.0, bias: -3452.772, rate: -3
487.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR -2.4400115 -0.1018236 1.1329852
ACC -7006 12182 3076
BAT 0
BAR 102961
Yaw error: 2.4400115
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 3.0, bias: -1756.7325, rate: -1774.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: -3061.584, rate: -3092.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: 2.0, bias: -4746.7324, rate: -4794.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -4599.1084
, rate: -4645.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -3601.98, rate: -3638.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -3967.2275, rate: -4007.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000
9901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -5421.584, rate: -5476.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt
  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -6999.7026, rate: -7070.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { 
angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -9719.307, rate: -9817.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measur
ement_noise: 0.0, angle: -8.0, bias: -11307.128, rate: -11421.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 
-10.0, bias: -12604.949, rate: -12732.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: -10477.326, rate: -10583.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: -7392.277, rate: -7467.0, error_covariance: [[0.0, 
0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -5097.4253, rate: -5149.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
R
aw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -3978.7126, rate: -4019.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3854.059, rate: -3893.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias
_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -4072.97, rate: -4114.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measur
ement_noise: 0.0, angle: -1.0, bias: -5189.9995, rate: -5242.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -555
2.5737, rate: -5608.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: -4076.2373, rate: -4119.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: -3149.5046, rate: -3183.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: -1086.1385, rate: -1099.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Ra
w Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: -4471.188, rate: -4518.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilte
r { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: -6227.6235, rate: -6292.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: -5180.0986, rate: -5234.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: -20.0, bias: -4934.6533, rate: -4986.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: -5302.
9697, rate: -5358.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: -5433.861, rate: -5490.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -4322.079, rate: -4367.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -2722.079, rate: -2751.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw
 Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: -736.93066, rate: -746.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: 164.05939, rate: 164.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: -17.0, bias: 399.70294, rate: 402.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, ang
le: -16.0, bias: 1230.297, rate: 1241.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: 4572.9697, rate: 4617.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: 11150.296, rate: 11260.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -20.0, bias: 17765.346, rate: 17941.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Ra
w Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: 22315.146, rate: 22536.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
r
oll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: 17441.484, rate: 17615.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0
.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 12247.326, rate: 12369.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measur
ement_noise: 0.0, angle: -6.0, bias: 8408.515, rate: 8492.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 8049.9
995, rate: 8130.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 8379.604, rate: 8463.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 8583.563, rate: 8669.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009
901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 10303.465, rate: 10406.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mod
e
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -11.0, bias: 11474.355, rate: 11588.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { a
ngle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: 8651.881, rate: 8737.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 1.0798005 -0.5120189 2.6428072
ACC -954
2 824 12644
BAT 0
BAR 102957
Yaw error: -1.0798005
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -15.0, bias: 8338.118, rate: 8420.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: 8173.861, rate: 8254.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -17.0, bias: 5211.584, rate: 5262.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilt
er { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -18.0, bias: 3124.5542, rate: 3154.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias
_noise: 0.0, measurement_noise: 0.0, angle: -19.0, bias: 2666.2375, rate: 2691.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angl
e: -20.0, bias: 3592.0789, rate: 3626.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -21.0, bias: 4704.059, r
ate: 4749.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -23.0, bias: 5872.5737, rate: 5929.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 7607.722, rate: 7684.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990107
7]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 10070.099, rate: 10170.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Kalm
anFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: 10868.217, rate: 10976.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 9641.386, rate: 9737.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, 
angle: -7.0, bias: 8099.702, rate: 8180.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 6
285.643, rate: 6348.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 4398.4155, rate: 4442.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 2993.3662, rate: 3023.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 
0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 2644.7522, rate: 2671.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf
, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 2136.8315, rate: 2158.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 838.7128, rate: 847.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_nois
e: 0.0, angle: -1.0, bias: -981.08905, rate: -991.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 
-2532.475, rate: -2558.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -3358.2175, rate: -3392.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3008.6135, rate: -3039.0, error_covariance: [[0.0, 0.0], [-5.96046
45e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -3102.673, rate: -3134.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3136.2373, rate: -3168.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Kal
manFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3530.2969, rate: -3566.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise
: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -2536.2375, rate: -2562.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 
0.0, angle: -4.0, bias: -496.63364, rate: -502.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -1357.0297, rate:
 -1371.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -4395.5444, rate: -4440.0, error_covariance
: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -8747.029, rate: -8835.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -16376.633, rate: -16541.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode

Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -18874.652, rate: -19064.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { an
gle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: -9131.881, rate: -9223.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 
0.0, measurement_noise: 0.0, angle: 5.0, bias: -4849.01, rate: -4897.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 6.0, bi
as: -5128.3164, rate: -5179.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 7.0, bias: -7401.6826, rate: -7475
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 9.0, bias: -10642.475, rate: -10748.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -16.0, bias: -15916.236, rate: -16077.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -18277.03, rate: -18461.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -16159.899, rate: -16322.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle
_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -13512.475, rate: -13648.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measureme
nt_noise: 0.0, angle: -6.0, bias: -9867.722, rate: -9967.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0,
 bias: -5195.4453, rate: -5248.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -1455.8414, rate: -1471.0, error_
covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 191.48514, rate: 193.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -101.58415, rate: -103.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw
 Mode
DTT: 10ms
MTR: 0 0 0 0
YPR 1.0913217 0.56411237 -0.5767487
ACC 20406 530 -4902
BAT 0
BAR 102966
Yaw error: -1.0913217
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_nois
e: 0.0, angle: -3.0, bias: 2749.8018, rate: 2777.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 5996.3364, rate
: 6056.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 11048.812, rate: 11159.0, error_covariance:
 [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 15616.038, rate: 15772.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990107
7]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 15448.712, rate: 15603.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
rol
l kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 9528.613, rate: 9624.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, b
ias_noise: 0.0, measurement_noise: 0.0, angle: 3.0, bias: 5339.3066, rate: 5393.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_n
oise: 0.0, angle: 4.0, bias: 2651.0889, rate: 2678.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: 854.0593, rate
: 863.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: 324.3564, rate: 328.0, error_covariance: [[0.
0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -55.84158, rate: -56.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Ra
w Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -336.03958, rate: -339.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
rol
l kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: -383.56433, rate: -387.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias: 363.96036, rate: 368.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_
noise: 0.0, angle: 3.0, bias: 313.56433, rate: 317.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: -103.16831, ra
te: -104.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 914.6534, rate: 924.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 2398.8118, rate: 2423.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] 
}
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 2731.4849, rate: 2759.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 2857.2275, rate: 2886.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_n
oise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 2230.4949, rate: 2253.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise:
 0.0, angle: 2.0, bias: 1153.2672, rate: 1165.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 767.12866, rate: 77
5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 914.6534, rate: 924.0, error_covariance:
 [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: 370.09897, rate: 374.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -203.06929, rate: -205.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf
, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -596.13855, rate: -602.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -809.0098, rate: -817.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noi
se: 0.0, angle: 1.0, bias: -578.3168, rate: -584.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -575.34
65, rate: -581.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -874.3564, rate: -883.0, error_covar
iance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1188.1188, rate: -1200.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000
9901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1536.6335, rate: -1552.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mo
de
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -2165.3464, rate: -2187.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_nois
e: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -816.7326, rate: -825.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, mea
surement_noise: 0.0, angle: -1.0, bias: -196.93068, rate: -199.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0
, bias: -49.405937, rate: -50.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -24.554453, rate: -2
5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -14.653464, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.96
04645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 2.1782176, rate: 2.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 
Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 9.108911, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 5.1485143, rate: 5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, 
measurement_noise: 0.0, angle: -3.0, bias: 2.2772276, rate: 2.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 3.
2673266, rate: 3.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 5.2475243, rate: 5.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 6.237623, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 5.2475243, rate: 5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 1
1ms
MTR: 0 0 0 0
YPR 2.5101786 -0.5348459 -0.89336747
ACC -620 -442 14626
BAT 0
BAR 102957
Yaw error: -2.5101786
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias
: 6.237623, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 9.20792, rate: 9.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 9.30693, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 10.297029, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll 
kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 10.297029, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise:
 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 9.30693, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measuremen
t_noise: 0.0, angle: -4.0, bias: 10.297029, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 9.30693, ra
te: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 13.267325, rate: 13.0, error_covariance: [[0
.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 14.257424, rate: 14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilt
er { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 10.297029, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_no
ise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 11.2871275, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5
.0, bias: 11.386138, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 9.40594, rate: 9.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 9.40594, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 
0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 9.40594, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mod
e
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 8.415841, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 8.415841, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, meas
urement_noise: 0.0, angle: -5.0, bias: 8.415841, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 10.3960
39, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 21.287127, rate: 21.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 36.13861, rate: 36.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077
]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 40.099007, rate: 40.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf
, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 25.247522, rate: 25.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_
noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 19.306929, rate: 19.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measureme
nt_noise: 0.0, angle: -5.0, bias: 14.356435, rate: 14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 12.475246,
 rate: 12.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 8.514851, rate: 8.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 7.524752, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
R
aw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 8.514851, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  Ka
lmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 9.50495, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: -6.0, bias: 8.514851, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 
-6.0, bias: 9.50495, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 8.514851, rate: 8.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 7.524752, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
r
oll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 4.5544553, rate: 4.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 4.5544553, rate: 4.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_no
ise: 0.0, angle: -6.0, bias: 4.5544553, rate: 4.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 7.524752, rate: 
7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 8.514851, rate: 8.0, error_covariance: [[0.0, 0.
0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 10.4950485, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mo
de
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 11.485147, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 11.584158, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_no
ise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 10.594059, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: -7.0, bias: 11.584158, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 10.594059, rate: 10.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 10.594059, rate: 10.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 2.5204322 -0.23630495 -0.31966087
ACC -712 0 14774
BAT 0
BAR 102952
Yaw error: -2.5204322
State: FullControl

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_nois
e: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 9.60396, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: -7.0, bias: 10.594059, rate: 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 9.60396, rate: 9.0, error_
covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 8.613861, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.960
4645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 9.60396, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw
 Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 9.60396, rate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter {
 angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 8.613861, rate: 8.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measuremen
t_noise: 0.0, angle: -7.0, bias: 7.6237617, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias
: 6.6336627, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 8.613861, rate: 8.0, error_covariance: [[0.
0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 6.6336627, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009
901077]] }
Raw Mode
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 4.653465, rate: 4.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 4.653465, rate: 4.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise:
 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 5.6435637, rate: 5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -7.0, bias: 6.6336627, rate: 6.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 9.60396, r
ate: 9.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 11.584158, rate: 11.0, error_covariance: [[0.0, 0.0], [-5
.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 15.544554, rate: 15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }

Raw Mode
Raw Mode
roll kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 17.524752, rate: 17.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
roll kf, dt  KalmanFilter 
{ angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 15.544554, rate: 15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode"""
terminal_data_pitch="""
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Recei
ved command: 31	Received value: 0
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalm
anFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0
.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noi
se: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rat
e: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: 
[[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
DTT: 10ms
MTR: 0 0 0 0
YPR 0.06335196 -0.052872155 -0.08211741
ACC -694 -54 14766
BAT 0
BAR 102978
Yaw error: -0.06335196
State: FullControl

Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 
0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, b
ias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.96046
45e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077
]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146,
 rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 
0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch k
f, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -50.495045, rate: -51.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter
 { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, meas
urement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0
.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Last byte is : 62, ignoring message
Raw Mode
Deserialization failed, ignoring message
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_
noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_nois
e: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485
146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000
9901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mod
e
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { an
gle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 
0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, b
ias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.96046
45e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077
]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_nois
e: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -5
2.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 
0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mod
e
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter
 { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, meas
urement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0
.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
DTT:
 10ms
MTR: 0 0 0 0
ACC -674 -100 14782
BAT 0
BAR 102971

Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 
Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  
KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_nois
e: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement
_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243,
 rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -51.485146, rate: -52.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -52.475243, rate: -53.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901
077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -90.09901, rate: -91.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw
 Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -159.40593, rate: -161.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_
noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -194.05939, rate: -196.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0
, measurement_noise: 0.0, angle: 0.0, bias: -322.77225, rate: -326.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bia
s: -528.7128, rate: -534.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -832.6732, rate:
 -841.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1078.2178, rate: -1089.0, error_covariance: [[0.0, 0.0], 
[-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1335.6434, rate: -1349.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1391.089, rate: -1405.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Ka
lmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1470.2969, rate: -1485.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1566.3365, rate: -1582.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measureme
nt_noise: 0.0, angle: 0.0, bias: -1029.7029, rate: -1040.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0,
 bias: 10.8910885, rate: 11.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 996.13855, rate: 1006.0, error_cova
riance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 1583.1682, rate: 1599.0, error_covariance: [[0.0, 0.0], [-5.960
4645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1984.2573, rate: 2004.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mo
de
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 2062.475, rate: 2083.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Ka
lmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1964.4553, rate: 1984.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise
: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1756.5345, rate: 1774.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: -1.0, bias: 1627.8217, rate: 1644.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 1265.5444
, rate: 1278.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 814.0593, rate: 822.0, error_covaria
nce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 490.297, rate: 495.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 998.3168, rate: 1008.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pit
ch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1714.1583, rate: 1731.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_
noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 2572.574, rate: 2598.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: -3.0, bias: 2468.6138, rate: 2493.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bia
s: 1982.4751, rate: 2002.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1104.2573, rate: 1115.0,
 error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 310.198, rate: 313.0, error_covariance: [[0.0, 0.0], [-5.9604645e
-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -93.76237, rate: -95.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mod
e
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -22.475246, rate: -23.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 22.079206, rate: 22.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -488.81186, rate: -494.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, an
gle: -2.0, bias: -1134.4553, rate: -1146.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -2007.72
27, rate: -2028.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR -0.7209549 0.6618452 0.17106281
ACC 5452 1504 8958
BAT 0
BAR 102967
Yaw error: 0.7209549
State: FullControl

Raw Mode
Raw Mode
pitch kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1909.8019, rate: -1929.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle
_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -2477.2275, rate: -2502.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measuremen
t_noise: 0.0, angle: 0.0, bias: -2740.5938, rate: -2768.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, 
bias: -2707.0295, rate: -2734.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -2774.2573, rate: -2802.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -3251.584, rate: -3284.0, error_covariance: [[0.0, 
0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 6.0, bias: -3125.3462, rate: -3156.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
R
aw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 12.0, bias: -2728.9106, rate: -2755.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf
, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 16.0, bias: -1645.1484, rate: -1660.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 19.0, bias: 235.74255, rate: 240.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement
_noise: 0.0, angle: 20.0, bias: 1742.5741, rate: 1762.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 22.0, bias: 
1907.7227, rate: 1929.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 1567.2277, rate: 1583.0, err
or_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 1113.7623, rate: 1125.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8
, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 737.6237, rate: 745.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Ra
w Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 931.7821, rate: 941.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 17.0, bias: 1844.8513, rate: 1865.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: 13.0, bias: 2772.9702, rate: 2802.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 4.0, bias
: 1484.7523, rate: 1500.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -147.42574, rate
: -149.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -350.39603, rate: -354.0, error_covariance: [[0.0, 0.0],
 [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -744.4554, rate: -752.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1417.7227, rate: -1432.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  
KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1708.8118, rate: -1726.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_nois
e: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -1903.6632, rate: -1923.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_no
ise: 0.0, angle: -4.0, bias: -2216.4355, rate: -2239.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 -10.0, bias: -2855.4453, rate: -2885.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -834.3564, rate: -843.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 601.08905, rate: 607.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 790.19794, rate: 798.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mo
de
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 442.67325, rate: 447.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Ka
lmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 330.79205, rate: 334.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise:
 0.0, measurement_noise: 0.0, angle: -2.0, bias: 608.1188, rate: 614.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0,
 angle: -4.0, bias: 1344.9504, rate: 1358.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 12.0, bias: 2311.683, ra
te: 2336.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 1112.8712, rate: 1124.0, error_covariance
: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -537.5247, rate: -543.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -830.693, rate: -839.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitc
h kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -795.14844, rate: -803.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -859.5049, rate: -868.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, 
measurement_noise: 0.0, angle: 0.0, bias: -1129.7029, rate: -1141.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bia
s: -1197.9207, rate: -1210.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -1851.188, rate: -1870
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -2477.7227, rate: -2503.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: -2145.8413, rate: -2168.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -196.73267, rate: -199.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
DTT: 10ms
MTR: 0 0
 0 0
YPR 2.8842134 0.42417186 -2.88306
ACC 14478 -722 -8542
BAT 0
BAR 102984
Yaw error: -2.8842134
State: FullControl

Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 449.70
294, rate: 454.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 522.9703, rate: 528.0, error_covariance: [[0.0, 
0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 452.67325, rate: 457.0, error_covariance: [[0.0, 0.0], [-5.9604645e-
8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 702.17816, rate: 709.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitc
h kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1356.7325, rate: 1370.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { an
gle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 2101.485, rate: 2122.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measureme
nt_noise: 0.0, angle: -1.0, bias: 1723.8612, rate: 1741.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0,
 bias: -42.475243, rate: -43.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -505.84155, rate: -511.0, error_co
variance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -451.4851, rate: -456.0, error_covariance: [[0.0, 0.
0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -376.3366, rate: -380.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw M
ode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -676.23755, rate: -683.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  
KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -749.5049, rate: -757.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_nois
e: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -918.7128, rate: -928.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 
0.0, angle: -2.0, bias: -1745.3464, rate: -1763.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -2358.9106, rat
e: -2383.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -1626.1385, rate: -1643.0, error_covaria
nce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 896.13855, rate: 905.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 649.60394, rate: 656.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 180.29701, rate: 182.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle
_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -76.13861, rate: -77.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0
, measurement_noise: 0.0, angle: -1.0, bias: 155.54454, rate: 157.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bia
s: 624.85144, rate: 631.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 1590.2969, rate: 1606.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 2901.386, rate: 2930.0, error_covariance: [[0.0, 0.0], [-5.9604645
e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1670.3959, rate: 1687.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -699.0098, rate: -706.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -809.99994, rate: -818.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: -557.6237, rate: -563.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: 2.0, bias: -451.68314, rate: -456.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 2.0, bias: -693.2673,
 rate: -700.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -653.56433, rate: -660.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -783.1683, rate: -791.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099
01077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1790.99, rate: -1809.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitc
h kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -1980.792, rate: -2001.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { a
ngle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -1602.4751, rate: -1619.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measu
rement_noise: 0.0, angle: -4.0, bias: 260.79205, rate: 263.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2
.0, bias: 274.4554, rate: 277.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -179.00989, rate: -181.0, error_c
ovariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -365.1485, rate: -369.0, error_covariance: [[0.0, 0.0], [-5
.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 19.999998, rate: 20.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 
Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 794.2574, rate: 802.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  K
almanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 2111.188, rate: 2132.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise
: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 3075.5444, rate: 3106.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: -1.0, bias: 2071.386, rate: 2092.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -129.70296, rate: -1
31.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -879.3069, rate: -888.0, error_covariance: [[0.
0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 10ms
MTR: 0 0 0 0
YPR 0.03231285 -0.1412075 -0.39862117
ACC 8978 -4612 16816
BAT 0
BAR 102972
Yaw error: -0.03231285
State: FullControl

Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_
noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -1130.792, rate: -1142.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0
, measurement_noise: 0.0, angle: 1.0, bias: -1421.8811, rate: -1436.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bi
as: -1488.1187, rate: -1503.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1219.7029, rate: -12
32.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -948.4158, rate: -958.0, error_covariance: [[0.0, 0.0], [-5.
9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -765.14844, rate: -773.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -467.02966, rate: -472.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -357.02966, rate: -361.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -36.33663, rate: -37.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1070.594, rate: 1081.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1711.188, rate: 1728.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bi
as_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 1463.5642, rate: 1478.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, an
gle: 0.0, bias: 1104.9504, rate: 1116.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 694
.95044, rate: 702.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 244.45543, rate: 247.0, error_covariance: [[0.
0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -114.950485, rate: -116.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -163.46533, rate: -165.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch k
f, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 84.0594, rate: 85.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_nois
e: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: 117.72276, rate: 119.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise:
 0.0, angle: 1.0, bias: 67.227715, rate: 68.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -397.1
287, rate: -401.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -1432.6732, rate: -1447.0, error_covari
ance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1347.4257, rate: -1361.0, error_covariance: [[0.0, 0.0], [-5.96
04645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -1377.0297, rate: -1391.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw
 Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -1279.0098, rate: -1292.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -238.31682, rate: -241.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 
0.0, measurement_noise: 0.0, angle: -4.0, bias: 626.13855, rate: 632.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0,
 angle: -4.0, bias: 970.693, rate: 980.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1330.99, rate: 1344.0, e
rror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 1906.1384, rate: 1925.0, error_covariance: [
[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 2025.9404, rate: 2046.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1421.8811, rate: 1436.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch
 kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 580.198, rate: 586.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 54.45544, rate: 55.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise
: 0.0, angle: 0.0, bias: -326.73264, rate: -330.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -294.95047, rat
e: -298.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -27.62376, rate: -28.0, error_covariance:
 [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -191.98018, rate: -194.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -32.475246, rate: -33.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Ra
w Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 763.6633, rate: 771.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 763.6633, rate: 771.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: -4.0, bias: 518.2178, rate: 523.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 7
65.7425, rate: 773.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 936.9306, rate: 946.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1011.18805, rate: 1021.0, error_covariance: [[0.0, 0.0], [-5.960
4645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 769.4059, rate: 777.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw
 Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 0.59107447 -0.3657829 0.012951383
ACC -3004 420 14948
BAT 0
BAR 102972
Yaw error: -0.59107447
State: FullControl

Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, an
gle: 0.0, bias: 16.831682, rate: 17.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: 9.90099, rate:
 10.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -399.99997, rate: -404.0, error_covariance: [[0.0, 0.0], [-5
.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -893.9603, rate: -903.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -421.58414, rate: -426.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -133.46533, rate: -135.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -353.1683, rate: -357.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_n
oise: 0.0, angle: -4.0, bias: -541.18805, rate: -547.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bi
as: -446.03958, rate: -451.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 140.099, rate: 141.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: 1512.2771, rate: 1527.0, error_covariance: [[0.0, 0.0], [
-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 1625.0494, rate: 1641.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 1271.4851, rate: 1284.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kalm
anFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 917.9207, rate: 927.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.
0, measurement_noise: 0.0, angle: 0.0, bias: 779.2079, rate: 787.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise:
 0.0, angle: 0.0, bias: 102.97029, rate: 104.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -624.75244, rate: -
631.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -889.0098, rate: -898.0, error_covariance: [[
0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -773.0693, rate: -781.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]]
 }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -480.89105, rate: -486.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw M
ode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -0.59405935, rate: -1.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_no
ise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 55.0495, rate: 55.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, meas
urement_noise: 0.0, angle: -7.0, bias: -535.94055, rate: -542.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -9.0, bias: -
1078.3168, rate: -1090.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -12.0, bias: -973.0692, rate: -984.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: 251.88116, rate: 253.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -14.0, bias: 1919.2078, rate: 1937.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw
 Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -11.0, bias: 2492.178, rate: 2516.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter
 { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 801.4851, rate: 809.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0,
 bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -185.94058, rate: -188.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -1.0, bias: -24.653463, rate: -25.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -433.4
653, rate: -438.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -1917.5247, rate: -1937.0, error_covariance: [[
0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3109.5046, rate: -3141.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8
, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -2459.8018, rate: -2485.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Ra
w Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 600.79205, rate: 606.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 954.2574, rate: 963.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, 
measurement_noise: 0.0, angle: -8.0, bias: 209.70296, rate: 211.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angl
e: -7.0, bias: -485.4455, rate: -491.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -472.77225, rate: -478.0, 
error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 143.86137, rate: 145.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 747.6237, rate: 755.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mod
e
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 885.24744, rate: 894.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  Kal
manFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 314.95047, rate: 318.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -551.3861, rate: -557.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_n
oise: 0.0, angle: -2.0, bias: -955.24744, rate: -965.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 10ms
MTR: 0 0 0 0
YPR 0.75914246 -0.115707695 0.06282667
ACC -2544 1602 15892
BAT 0
BAR 102974
Yaw error: -0.75914246
Sta
te: FullControl

Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -907.42566, rate: -917.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -323.1683, rate: -327.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { ang
le_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -7.0, bias: 191.78217, rate: 193.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0
.0, measurement_noise: 0.0, angle: -8.0, bias: -226.93068, rate: -230.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -11.0
, bias: -735.5445, rate: -744.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -13.0, bias: -497.72275, rate: 
-504.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -22.0, bias: 596.2376, rate: 600.0, error_covariance: [[0.0, 
0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -22.0, bias: 1482.3761, rate: 1495.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -22.0, bias: 2302.178, rate: 2323.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, 
dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -10.0, bias: 2386.1384, rate: 2409.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: 1044.1583, rate: 1054.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_n
oise: 0.0, angle: -4.0, bias: -125.34653, rate: -127.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle:
 -2.0, bias: -124.55444, rate: -126.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -213.66335, rate: -216.0, e
rror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -945.3465, rate: -955.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -2522.475, rate: -2548.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 
Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -4.0, bias: -3626.3364, rate: -3663.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, d
t  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: -2622.277, rate: -2649.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias
_noise: 0.0, measurement_noise: 0.0, angle: -6.0, bias: -615.2475, rate: -622.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_no
ise: 0.0, angle: -7.0, bias: 141.28712, rate: 142.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bias: 218.
61385, rate: 220.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -283.86136, rate: -287.0, error_
covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -489.99997, rate: -495.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -131.58415, rate: -133.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 843.6633, rate: 852.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 1931.782, rate: 1951.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.
0, measurement_noise: 0.0, angle: -2.0, bias: 2873.465, rate: 2902.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -8.0, bi
as: 3044.3562, rate: 3074.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -5.0, bias: 1506.4355, rate: 1521.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: -701.7821, rate: -709.0, error_covariance: [[0.0, 0.0],
 [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -1128.6138, rate: -1140.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990
1077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -663.3663, rate: -670.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  K
almanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -135.64355, rate: -137.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 
0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 1.0, bias: -5.0495048, rate: -5.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.
0, angle: 0.0, bias: -131.68315, rate: -133.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bia
s: -381.18808, rate: -385.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -342.47522, rate: -346.0, error_covar
iance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -98.91088, rate: -100.0, error_covariance: [[0.0, 0.0], [-5.960
4645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: 37.72277, rate: 38.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode

pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 85.34653, rate: 86.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 210.099, rate: 212.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: -2.0, bias: 311.08908, rate: 314.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle
: -3.0, bias: 382.47522, rate: 386.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 330.99008, rate: 334.0, erro
r_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 214.1584, rate: 216.0, error_covariance: [[0.0, 0.0], [-
5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 107.227715, rate: 108.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 31.980196, rate: 32.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
ACC 4250 2490 13888
BAT 0
BAR 102975

R
aw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -33.366333, rate: -34.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  K
almanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -104.65346, rate: -106.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise:
 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -163.06929, rate: -165.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise
: 0.0, angle: -3.0, bias: -217.52473, rate: -220.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -2.0, bias: 
-255.24751, rate: -258.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -279.90097, rate: -283.0, error_covarian
ce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -263.06927, rate: -266.0, error_covariance: [[0.0, 0.0], [-5.96046
45e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -150.19801, rate: -152.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mod
e
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -120.49504, rate: -122.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  K
almanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -128.41583, rate: -130.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noi
se: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -121.48514, rate: -123.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise
: 0.0, angle: -3.0, bias: -76.93069, rate: -78.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -64.059
4, rate: -65.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -35.34653, rate: -36.0, error_covari
ance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 29.0099, rate: 29.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 61.683163, rate: 62.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitc
h kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 13.168316, rate: 13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, 
bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -46.23762, rate: -47.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, me
asurement_noise: 0.0, angle: -3.0, bias: -50.198017, rate: -51.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 
-75.94059, rate: -77.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -117.52474, rate: -119.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -184.85147, rate: -187.0, error_covariance: [[0.0, 0.0], [-5.9604645
e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -229.40593, rate: -232.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 
Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -186.83167, rate: -189.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  Kal
manFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -92.77227, rate: -94.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -32.376236, rate: -33.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -3.0, bias: -0.6930693, rate: -1.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -12.574
257, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -25.445543, rate: -26.0, error_covariance: [[0.0
, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -31.386137, rate: -32.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -60.099007, rate: -61.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode

pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -84.85148, rate: -86.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter {
 angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -91.78217, rate: -93.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measur
ement_noise: 0.0, angle: -3.0, bias: -60.099007, rate: -61.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3
.0, bias: -29.40594, rate: -30.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -30.396038, rate: -31.0
, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -70.9901, rate: -72.0, error_covariance: [[0.0, 0.
0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -106.63366, rate: -108.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw
 Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -76.93069, rate: -78.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt 
 KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -17.524752, rate: -18.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_no
ise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: 7.227722, rate: 7.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.
0, angle: -3.0, bias: -34.356434, rate: -35.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -93.76237,
 rate: -95.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -85.841576, rate: -87.0, error_covaria
nce: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
pitch kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -3.0, bias: -71.980194, rate: -73.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099
01077]] }
Raw Mode

"""
terminal_data_yaw="""
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -12.871286, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode

yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, me
asurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.
861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Received command: 31	Received value: 0
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, ang
le: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, erro
r_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5
.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw M
ode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle
: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_
covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.
0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mod
e
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanF
ilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_nois
e: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0,
 error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0]
, [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }

Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  
KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise:
 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
DTT: 10ms
MTR: 0 0 0 0
YPR 0.06236829 -0.058942914 -0.078616895
ACC -758 -26 14770
BAT
 0
BAR 103013
Yaw error: -0.06236829
State: FullControl

Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode

yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, me
asurement_noise: 0.0, angle: 0.0, bias: -12.871286, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.
861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_cov
ariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009
901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noi
se: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, meas
urement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.85
1484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8,
 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw
 Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { an
gle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.
0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias:
 -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, erro
r_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0
.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw M
ode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0,
 measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -
13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_
covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mod
e
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_
noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13
.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0,
 error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e
-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter {
 angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise:
 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bi
as: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, e
rror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Ra
w Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 0.08285355
 -0.0601316 -0.08040966
ACC -750 -34 14796
BAT 0
BAR 103015
Yaw error: -0.08285355
State: FullControl

Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate
: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901
077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise:
 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.
0, angle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.86138
5, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990107
7]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt 
 KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0
.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0,
 angle: 0.0, bias: -12.871286, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385,
 rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0],
 [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00
09901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  K
almanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0
, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, a
ngle: 0.0, bias: -14.851484, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.
861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0
, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009
901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kal
manFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noi
se: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise:
 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -12.87
1286, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 
0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.000990
1077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -12.871286, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise
: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0
.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901
077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bia
s_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.
0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.86138
5, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: 0.0, bias: -13.861385, rate: -14.0, error_covariance: [[0.0, 0.0
], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.00099010
77]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  Kalman
Filter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise
: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 9ms
MTR: 0 0 0 0
YPR 0.10351563 -0.060618833 -0.080963925
ACC -764 -28 14766
BAT 0
BA
R 103011
Yaw error: -0.10351563
State: FullControl

Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -14.752474, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.960464
5e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
ya
w kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angl
e_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_
noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias
: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance
: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mo
de
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter {
 angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measure
ment_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, ang
le: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -14.752474, rate: -15.0, error_covariance: [[0.0, 0.0], 
[-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
R
aw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFil
ter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise
: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.
0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -14.752474, rate: -15.0, error_covariance: [[0.0, 0
.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw M
ode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_
noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise
: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate:
 -14.0, error_covariance: [[0.0, 0.0], [-5.9
604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mo
de
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  Kalma
nFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -14.752474, rate: -15.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0
, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, ang
le: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, er
ror_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], 
[-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
R
aw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -12.772276, rate: -13.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  
KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise
: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0
, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, r
ate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance:
 [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]
] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf,
 dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_
noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
DTT: 11ms
MTR: 0 0 0 0
YPR 0.12491199 -0.06042334 -0.081354916
ACC -762 -14 14752
BAT 0

BAR 103010
Yaw error: -0.12491199
State: FullControl

Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009
901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode

Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_n
oise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, m
easurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -
13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14
.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604
645e-8, 0.0009901077]] }
Raw Mode
Raw Mode
yaw kf, dt  KalmanFilter { angle_noise: 0.0, bias_noise: 0.0, measurement_noise: 0.0, angle: -1.0, bias: -13.762375, rate: -14.0, error_covariance: [[0.0, 0.0], [-5.9604645e-8, 0.0009901077]] }
Raw 

"""


pattern = r"KalmanFilter\s*{.*?angle:\s*(-?\d+\.\d+),\s*bias:\s*(-?\d+\.\d+),\s*rate:\s*(-?\d+\.\d+),"

matches = re.findall(pattern, terminal_data_pitch)

time_steps = [i for i in range(len(matches))]
angles = [float(m[0]) for m in matches]

plt.figure(figsize=(10, 6))

plt.subplot(3, 1, 1)
plt.plot(time_steps, angles, label=' Pitch Angle', color='r')
plt.title('Pitch Angle over Time')
plt.xlabel('Time Step')
plt.ylabel('pitch angle')
plt.legend()


matches = re.findall(pattern, terminal_data_roll)

time_steps = [i for i in range(len(matches))]
angles = [float(m[0]) for m in matches]

plt.subplot(3, 1, 2)
plt.plot(time_steps, angles, label='Roll angle', color='b')
plt.title('Roll angle over Time')
plt.xlabel('Time ')
plt.ylabel('Roll angle')
plt.legend()

matches = re.findall(pattern, terminal_data_yaw)

time_steps = [i for i in range(len(matches))]
angles = [float(m[0]) for m in matches]


plt.subplot(3, 1, 3)
plt.plot(time_steps, angles, label='Yaw angle', color='g')
plt.title('Yaw angle over Time')
plt.xlabel('Time Step')
plt.ylabel('yaw angle ')
plt.legend()

# Adjust layout and show the plot
plt.tight_layout()
plt.show()
