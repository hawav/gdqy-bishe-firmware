use rtt_target::{rprint, rprintln};

use crate::{can::Motor, start_buzzer, stop_buzzer};
use num_traits::Float;
pub const MOTOR_COUNT_FOR_ONE_CAN: usize = 12;

// 15. 1.
#[rustfmt::skip]
const PID_CONFIGS: [PIDConfig; MOTOR_COUNT_FOR_ONE_CAN * 2] = [
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0.2 }, // 0 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0.2 }, // 1 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0.2 }, // 2 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0.2 }, // 3 底盘电机
    PIDConfig { fb:FeedbackType::Speed, p: 20., i: 0. }, // 4 供弹电机
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 5
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 6
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 7
    PIDConfig { fb:FeedbackType::Angle, p: 20., i: 1. }, // 8
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 9
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 10
    PIDConfig { fb:FeedbackType::Speed, p: 15., i: 0. }, // 11
    PIDConfig { fb:FeedbackType::Speed, p: 25., i: 0. }, // 12 摩擦轮电机
    PIDConfig { fb:FeedbackType::Speed, p: 25., i: 0. }, // 13 摩擦轮电机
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
    motor_id: usize,
    config: PIDConfig,
    last_err: f32,
    target: f32,
    out: f32,
    actual: f32,
    err_fn: fn(usize, f32, f32) -> f32,
}

impl PID {
    pub fn new(
        motor_id: usize,
        current_value: f32,
        config: PIDConfig,
        err_fn: fn(usize, f32, f32) -> f32,
    ) -> Self {
        Self {
            motor_id,
            config,
            last_err: 0.,
            target: current_value,
            actual: current_value,
            out: 0.,
            err_fn,
        }
    }

    fn feedback(&mut self, actual: f32) {
        self.actual = actual;
        let err = (self.err_fn)(self.motor_id, self.target, actual);
        let delta_err = err - self.last_err;

        let PIDConfig { p, i, .. } = self.config;

        self.out += p * delta_err + i * err;

        self.out = if self.out < -1000. {
            -1000.
        } else if self.out > 1000. {
            1000.
        } else {
            self.out
        };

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

#[derive(Clone, Copy, Default)]
pub struct MotorValue {
    speed: f32,
    angle: f32,
    current: f32,
}

static mut RECENT: [Option<MotorValue>; MOTOR_COUNT_FOR_ONE_CAN * 2] =
    [None; MOTOR_COUNT_FOR_ONE_CAN * 2];

pub fn feedback(motor: Motor, speed: f32, angle: f32, current: f32) -> f32 {
    // return 0.;

    unsafe {
        RECENT[motor.linear_idx()] = Some(MotorValue {
            speed,
            angle,
            current,
        });
    }

    // match motor.linear_idx() {
    //     12..=13 => {
    //         // 摩擦轮电机
    //         unsafe {
    //             static mut LAST: f32 = 0.;
    //             let current =
    //                 RECENT[12].unwrap_or_default().current + RECENT[13].unwrap_or_default().current;

    //             // rprintln!("cur={}", current);
    //             if (current - LAST) > 3000. {
    //                 static mut COUNT: usize = 0;
    //                 rprintln!("COUNT={}", COUNT);
    //                 COUNT += 1;
    //                 // start_buzzer();
    //             } else {
    //                 // stop_buzzer();
    //             }

    //             LAST = current;

    //             // for _ in 0..(current.abs() / 100.) as isize {
    //             //     rprint!("#");
    //             // }
    //             // rprintln!()
    //         }
    //     }
    //     _ => {}
    // }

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
                    pid: PID::new(
                        motor.linear_idx(),
                        fb,
                        pid_config,
                        if motor.linear_idx() < 0 {
                            err_fn
                        } else {
                            |_, target, actual| target - actual
                        },
                    ),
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

fn err_fn(motor_idx: usize, target: f32, actual: f32) -> f32 {
    assert!(motor_idx < 4);

    let expect_ratio = unsafe {
        let expect_self = (match &MOTORS[motor_idx] {
            MotorState::Online { pid } => pid.target,
            _ => 0.,
        })
        .abs()
            + 0.00000001;

        let expect_total = (0..4).fold(0., |sum, idx| {
            sum + (match &MOTORS[idx] {
                MotorState::Online { pid } => pid.target,
                _ => 0.,
            })
            .abs()
                + 0.00000001
        });

        expect_self / expect_total
    };

    let actual_ratio = unsafe {
        let actual_self = (match &MOTORS[motor_idx] {
            MotorState::Online { pid } => pid.actual,
            _ => 0.,
        })
        .abs()
            + 0.00000001;

        let actual_total = (0..4).fold(0., |sum, idx| {
            sum + (match &MOTORS[idx] {
                MotorState::Online { pid } => pid.actual,
                _ => 0.,
            })
            .abs()
                + 0.00000001
        });

        actual_self / actual_total
    };

    rprintln!("expect {} actual {}", expect_ratio, actual_ratio);

    (target - actual) - (expect_ratio - actual_ratio) * 1000.
}
