use rtt_target::rprintln;

use crate::can::Motor;

pub const MOTOR_COUNT_FOR_ONE_CAN: usize = 12;

#[rustfmt::skip]
const PID_CONFIGS: [PIDConfig; MOTOR_COUNT_FOR_ONE_CAN * 2] = [
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 1. }, // 0 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 1. }, // 1 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 1. }, // 2 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 1. }, // 3 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 4 供弹电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 5
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 6
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 7
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 8
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 9
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 10
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 11
    PIDConfig { fb:FeedbackType::Speed, p: 20., i: 0. }, // 12 摩擦轮电机
    PIDConfig { fb:FeedbackType::Speed, p: 20., i: 0. }, // 13 摩擦轮电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 14
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 15
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 16
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 17
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 18
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 19
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 20
    PIDConfig { fb:FeedbackType::Angle, p: 15., i: 0.1 }, // 21 俯仰电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 22
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 23
];

#[derive(Debug, Clone, Copy)]
pub struct PIDConfig {
    fb: FeedbackType,
    p: f32,
    i: f32,
}

pub struct PID {
    config: PIDConfig,
    last_err: f32,
    target: f32,
    out: f32,
}

impl PID {
    pub fn new(current_value: f32, config: PIDConfig) -> Self {
        Self {
            config,
            last_err: 0.,
            target: current_value,
            out: 0.,
        }
    }

    fn feedback(&mut self, actual: f32) {
        let err = self.target - actual;
        let delta_err = err - self.last_err;

        let PIDConfig { p, i, .. } = self.config;

        self.out += p * delta_err + i * err;

        self.last_err = err;

        // rprintln!("A={} T={}", actual, self.target);
    }

    fn set_target(&mut self, speed: f32) {
        self.target = speed
    }
}

const OFFLINE_MOTOR: MotorState = MotorState::Offline;
static mut MOTORS: [MotorState; MOTOR_COUNT_FOR_ONE_CAN * 2] =
    [OFFLINE_MOTOR; MOTOR_COUNT_FOR_ONE_CAN * 2];

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum FeedbackType {
    Speed,
    Angle,
}

pub enum MotorState {
    Offline,
    Online { pid: PID },
}

pub fn set_target(r#type: FeedbackType, motor_idx: usize, target: f32) {
    unsafe {
        let motor = &mut MOTORS[motor_idx];
        match motor {
            MotorState::Offline => {}
            MotorState::Online { pid } => {
                assert_eq!(pid.config.fb, r#type);

                pid.set_target(target);
            }
        }
    }
}

pub fn feedback(motor: Motor, speed: f32, angle: f32) -> f32 {
    // return 0.;

    let pid_config = PID_CONFIGS[motor.linear_idx()];

    unsafe {
        let motor_state = &mut MOTORS[motor.linear_idx()];

        let fb = match pid_config.fb {
            FeedbackType::Speed => speed,
            FeedbackType::Angle => angle,
        };

        match motor_state {
            MotorState::Offline => {
                *motor_state = MotorState::Online {
                    pid: PID::new(fb, pid_config),
                };
                0.
            }
            MotorState::Online { pid } => {
                pid.feedback(fb);
                pid.out
            }
        }
    }
}

pub fn wait_for_init(motor_idx: usize) -> f32 {
    loop {
        match unsafe { &MOTORS[motor_idx] } {
            MotorState::Offline => {}
            MotorState::Online { pid } => return pid.target,
        }
    }
}
