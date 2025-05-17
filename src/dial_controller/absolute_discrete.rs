use cortex_m::interrupt::free;
use rtt_target::rprintln;
use weijun_dial::MR;

use super::{DialAlgorithm, SlowMovingPID};

const HOLDING_COUNT_DOWN: usize = 10000;

enum DialControllerState {
    StandBy,               // 已回中，待机
    Holding(usize),        // 用户操作中
    Homing(SlowMovingPID), // 回中
}

impl DialControllerState {
    const fn home() -> DialControllerState {
        DialControllerState::Homing(SlowMovingPID::new())
    }
}

pub struct RelativeDiscreteDialAlgo {
    state: MR<DialControllerState>,
}

impl RelativeDiscreteDialAlgo {
    pub const fn new() -> Self {
        Self {
            state: MR::new(DialControllerState::home()),
        }
    }
}

impl DialAlgorithm for RelativeDiscreteDialAlgo {
    fn handle_feedback(
        &self,
        context: &mut Context,
        angle: f32,
        normalized_angle: f32,
        speed: f32,
        anti_force: f32,
    ) -> f32 {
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
                DialControllerState::Homing(pid) => {
                    if is_user_holding {
                        rprintln!("回中过程中，用户抓着旋钮，切换到 Holding");
                        Some(DialControllerState::Holding(HOLDING_COUNT_DOWN))
                    } else {
                        let target_speed = pid.angle.update(angle);
                        // 限制速度
                        let target_speed = -target_speed.min(10.).max(-10.);
                        pid.speed.target = target_speed;
                        force = pid.speed.update(-speed);

                        if angle.abs() < 0.01 {
                            // 已到中心位置
                            rprintln!("已回中，切换到 StandBy");
                            Some(DialControllerState::StandBy)
                        } else {
                            None
                        }
                    }
                }
                DialControllerState::StandBy => {
                    if is_motor_moved {
                        rprintln!("检测到用户活动，唤醒！");
                        Some(DialControllerState::Holding(HOLDING_COUNT_DOWN))
                    } else {
                        None
                    }
                }
                DialControllerState::Holding(counter) => {
                    // 判断 angle 是否在运动范围内，如果超出运动范围，应用边界虚拟墙算法

                    if !is_user_holding && !is_motor_moved {
                        if *counter == 0 {
                            // 保存当前轴位置
                            // free(|cs| {
                            //     let axes = self.axes.0.borrow(cs);
                            //     let mut axes = axes.borrow_mut();
                            //     axes[0] = angle
                            // });
                            // 进入回中模式
                            rprintln!("检测不到用户活动，开始回中");
                            Some(DialControllerState::home())
                        } else {
                            Some(DialControllerState::Holding(*counter - 1))
                        }
                    } else {
                        Some(DialControllerState::Holding(HOLDING_COUNT_DOWN))
                    }
                }
            } {
                *state_ref = new_state;
            }
        });
        force
    }
}
