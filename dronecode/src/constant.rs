// Joystick Command Mappings
pub const LIFT_UP: i16 = 0;
pub const LIFT_NEUTRAL: i16 = 1;
pub const ROLL_RIGHT: i16 = 2;
pub const ROLL_LEFT: i16 = 3;
pub const PITCH_DOWN: i16 = 4;
pub const PITCH_UP: i16 = 5;
pub const YAW_RIGHT: i16 = 6;
pub const YAW_LEFT: i16 = 7;
pub const EXIT: i16 = 8;
pub const NEUTRAL: i16 = 9;

// Keyboard Control Commands
pub const KB_SAFE_MODE: i16 = 10;
pub const KB_PANIC_MODE: i16 = 11;
pub const KB_TRIM_THROTTLE_UP: i16 = 12;
pub const KB_TRIM_THROTTLE_DOWN: i16 = 13;
pub const KB_TRIM_ROLL_LEFT: i16 = 14;
pub const KB_TRIM_ROLL_RIGHT: i16 = 15;
pub const KB_TRIM_PITCH_UP: i16 = 16;
pub const KB_TRIM_PITCH_DOWN: i16 = 17;
pub const KB_TRIM_YAW_LEFT: i16 = 18;
pub const KB_TRIM_YAW_RIGHT: i16 = 19;
pub const KB_TRIM_YAW_CONTROL_P_UP: i16 = 20;
pub const KB_TRIM_YAW_CONTROL_P_DOWN: i16 = 21;
pub const KB_TRIM_ROLL_PITCH_CONTROL_P_UP: i16 = 22;
pub const KB_TRIM_ROLL_PITCH_CONTROL_P_DOWN: i16 = 23;
pub const KB_TRIM_ROLL_PITCH_CONTROL_D_UP: i16 = 24;
pub const KB_TRIM_ROLL_PITCH_CONTROL_D_DOWN: i16 = 25;

// Mode Transition Commands
pub const MANUAL_MODE: i16 = 26;
pub const CALIBRATION_MODE: i16 = 27;
pub const YAW_CONTROLLED_MODE: i16 = 28;
pub const FULL_CONTROL_MODE: i16 = 29;

pub const HEIGHT_CONTROL_MODE: i16 = 38;
pub const RAW_SENSING_MODE: i16 = 39;

// Special System Signals
pub const NO_JOYSTICK_CONNECTED: i16 = 30; // Joystick connection issue
pub const ACKNOWLEDGE_MESSAGE: i16 = 31; // ACK from receiver
pub const READ_LOGS: i16 = 40; // Request log dump

// UI Button Tuning Commands
pub const KP_CONST_PLUS: i16 = 32;
pub const KP_CONST_MINUS: i16 = 33;
pub const KD_CONST_PLUS: i16 = 34;
pub const KD_CONST_MINUS: i16 = 35;
pub const KI_CONST_PLUS: i16 = 36;
pub const KI_CONST_MINUS: i16 = 37;

// Mark keyboard processed
pub const KEYBOARD_AFTER: i16 = 41;
