

#[derive(Debug)]
pub enum StateError {
    ModeError,
}




#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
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
            _ => Err(ModeError),
        }
    }


