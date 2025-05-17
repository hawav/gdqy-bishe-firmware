use alloc::{
    boxed::Box,
    format,
    string::{String, ToString},
};
use cortex_m::interrupt::free;
use rtt_target::rprintln;
use weijun_dial::MR;

use crate::{
    context::{notify, with_active_context, Context},
    pid::PIDController,
    profile::ACTIVE_PROFILE,
    serial::u1_send,
};

pub mod absolute_continuous;
pub mod relative_continuous;
pub mod relative_discrete;

#[derive(Clone)]
pub struct SlowMovingPID {
    angle: PIDController,
    speed: PIDController,
}

impl SlowMovingPID {
    pub const fn new() -> Self {
        Self {
            angle: PIDController::new(100., 0., 0., (None, None)),
            speed: PIDController::new(30., 1.0, 0., (Some(-2000.), Some(2000.))),
        }
    }
}

pub enum DemonstrationState {
    GoingLeft(SlowMovingPID),
    GoingRight(SlowMovingPID),
    Homing(SlowMovingPID),
}

pub enum DialControllerState {
    Normal,
    Homing(SlowMovingPID),
    Demonstrating(DemonstrationState), // 演示
}

impl DialControllerState {
    const fn home(pos: f32) -> DialControllerState {
        let mut pid = SlowMovingPID::new();
        pid.angle.target = pos;
        DialControllerState::Homing(pid)
    }
}

pub trait DialAlgorithm {
    fn handle_feedback(
        &self,
        context: &mut Context,
        angle: f32,
        normalized_angle: f32,
        speed: f32,
        anti_force: f32,
        output_force: &mut f32,
    ) -> f32;
}

pub struct DialController {
    state: MR<DialControllerState>,
    axes: MR<[f32; 2]>,
    dial_algo: MR<Option<Box<dyn DialAlgorithm>>>,
}

unsafe impl Sync for DialController {}

impl DialController {
    const fn new() -> Self {
        Self {
            state: MR::new(DialControllerState::Normal),
            axes: MR::new([0.; 2]),
            dial_algo: MR::new(None),
        }
    }

    pub fn set_dial_algo(&self, algo: Box<dyn DialAlgorithm>) {
        free(|cs| *self.dial_algo.0.borrow(cs).borrow_mut() = Some(algo));
    }

    pub(crate) fn on_motor_feedback(&self, angle: f32, speed: f32, anti_force: f32) -> f32 {
        // rprintln!("anti_force={}", anti_force);
        let has_force_exceed = anti_force.abs() > 1000.;
        let is_user_holding = has_force_exceed;
        let is_motor_moved = speed.abs() > 10.;
        // rprintln!("angle={}", angle);

        // 在它 StandBy 时，如果有移动，那么进入 Holding 状态，意味着用户正在使用
        // 在它 Holding 时，如果没有移动，并且力一直都很小，意味着用户停止使用，进入 Homing，开始回中。（因为菜b hwj 来不及搞 NFC，所以按键板用有线连接，会缠起来）
        // 在 Homing 时，回中位置 + 速度双环 PID 默默工作，如果力超过了预期值，意味着用户意图操作旋钮，立即停止 PID 回到 Holding
        // 在 Homing 时，到达回中位置后，切换到 StandBy Mode，不再动作电机，监听电机反馈，等待用户操作。
        let state = &self.state.0;
        let mut force = 0.;
        free(|cs| {
            let mut state_ref = state.borrow(cs).borrow_mut();
            if let Some(new_state) = match &mut *state_ref {
                DialControllerState::Normal => {
                    // 判断 angle 是否在运动范围内，如果超出运动范围，应用边界虚拟墙算法
                    let profile = ACTIVE_PROFILE.get();

                    let left = profile.left;
                    let right = profile.right;
                    // let offset = free(|cs| {
                    //     let axes = self.axes.0.borrow(cs);
                    //     let axes = axes.borrow_mut();
                    //     axes[0]
                    // });

                    let normalized_angle = (angle - left) / (right - left);

                    let v: Option<f32> = with_active_context(|ctx| {
                        free(|cs| {
                            let algo = self.dial_algo.0.borrow(cs);
                            let mut algo = algo.borrow_mut();
                            if let Some(algo) = algo.as_mut() {
                                Some(algo.handle_feedback(
                                    ctx,
                                    angle,
                                    normalized_angle,
                                    speed,
                                    anti_force,
                                    &mut force,
                                ))
                            } else {
                                None
                            }
                        })
                    })
                    .flatten();

                    if let Some(v) = v {
                        unsafe {
                            static mut COUNTER: usize = 0;
                            if COUNTER == 0 {
                                notify(&format!("p{:.4}", v));
                                COUNTER = 20;
                            }
                            COUNTER -= 1;
                        }
                    }

                    None
                }
                DialControllerState::Demonstrating(state) => {
                    match state {
                        DemonstrationState::GoingLeft(pid) => {
                            let target_speed = pid.angle.update(angle);
                            // 限制速度
                            let target_speed = -target_speed.min(10.).max(-10.);
                            pid.speed.target = target_speed;
                            force = pid.speed.update(-speed);

                            if (angle - pid.angle.target).abs() < 0.01 {
                                // 已到达左极限
                                rprintln!("到达左极限");
                                let mut pid = pid.clone();
                                pid.angle.target = -0.1603;
                                Some(DialControllerState::Demonstrating(
                                    DemonstrationState::GoingRight(pid),
                                ))
                            } else {
                                None
                            }
                        }
                        DemonstrationState::GoingRight(pid) => {
                            let target_speed = pid.angle.update(angle);
                            // 限制速度
                            let target_speed = -target_speed.min(10.).max(-10.);
                            pid.speed.target = target_speed;
                            force = pid.speed.update(-speed);

                            if (angle - pid.angle.target).abs() < 0.01 {
                                // 已到达右极限
                                rprintln!("到达右极限");
                                let mut pid = pid.clone();
                                pid.angle.target = 0.;
                                Some(DialControllerState::Demonstrating(
                                    DemonstrationState::Homing(pid),
                                ))
                            } else {
                                None
                            }
                        }
                        DemonstrationState::Homing(pid) => {
                            let target_speed = pid.angle.update(angle);
                            // 限制速度
                            let target_speed = -target_speed.min(10.).max(-10.);
                            pid.speed.target = target_speed;
                            force = pid.speed.update(-speed);

                            if (angle - pid.angle.target).abs() < 0.01 {
                                // 已到达中心
                                rprintln!("到达中心");
                                Some(DialControllerState::Normal)
                            } else {
                                None
                            }
                        }
                    }
                }
                DialControllerState::Homing(pid) => {
                    let target_speed = pid.angle.update(angle);
                    // 限制速度
                    let target_speed = -target_speed.min(10.).max(-10.);
                    pid.speed.target = target_speed;
                    force = pid.speed.update(-speed);

                    if (angle - pid.angle.target).abs() < 0.01 {
                        // 已到中心位置
                        rprintln!("已回中，切换到 StandBy");
                        self.load_algo();
                        Some(DialControllerState::Normal)
                    } else {
                        None
                    }
                }
            } {
                *state_ref = new_state;
            }
        });
        force
    }

    fn handle_force_feedback(&self, angle: f32) -> f32 {
        rprintln!("{}", angle);
        // let x = angle * PI * 2.;
        // let v = (x).sin() + (5. * x).sin() * 1.;

        // v * 500.
        0.
    }

    fn load_algo(&self) {
        with_active_context(|ctx| {
            let mut algo = absolute_continuous::AbsoluteContinuousDialAlgo::new();
            self.set_dial_algo(Box::new(algo));
        });
    }

    // fn handle_holding(&self, angle: f32) -> f32 {
    //     // 判断 angle 是否在运动范围内，如果超出运动范围，应用边界虚拟墙算法
    //     let profile = ACTIVE_PROFILE.get();

    //     let left = -0.1.max(profile.left);
    //     let right = 0.1.min(profile.right);

    //     if angle < left {
    //         // 超出边界
    //         rprintln!("超出边界");

    //         (angle - left) * 10000.
    //     } else if angle > right {
    //         // 超出边界
    //         rprintln!("超出边界");

    //         (angle - right) * 10000.
    //     } else {
    //         // let offset = free(|cs| {
    //         //     let axes = self.axes.0.borrow(cs);
    //         //     let axes = axes.borrow_mut();
    //         //     axes[0]
    //         // });

    //         let normalized_angle = (angle - left) / (right - left);

    //         self.handle_force_feedback(normalized_angle)
    //     }
    // }
}

pub static DIAL_CONTROLLER: DialController = DialController::new();

pub fn get_state() -> String {
    free(|cs| match &*DIAL_CONTROLLER.state.0.borrow(cs).borrow() {
        DialControllerState::Normal => {
            with_active_context(|ctx| ctx.name.clone()).unwrap_or_else(|| "idle".to_string())
        }
        DialControllerState::Demonstrating(_) => "demonstrating".to_string(),
        DialControllerState::Homing(_) => "homing".to_string(),
        // DialControllerState::StandBy => "standby",
        // DialControllerState::Holding(_) => "holding",
    })
}

fn set_state(state: DialControllerState) {
    free(|cs| *DIAL_CONTROLLER.state.0.borrow(cs).borrow_mut() = state)
}

pub fn demonstrate() {
    let mut pid = SlowMovingPID::new();
    pid.angle.target = 0.2191;
    set_state(DialControllerState::Demonstrating(
        DemonstrationState::GoingLeft(pid),
    ));
}

pub fn go_to(pos: f32) {
    set_state(DialControllerState::home(pos));
}
