use core::f32::consts::PI;
use num_traits::Float;
use rtt_target::rprintln;
use weijun_dial::MR;

use crate::{context::Context, profile::ACTIVE_PROFILE};

use super::DialAlgorithm;

#[derive(Clone)]
pub enum FeedbackModel {
    None,
    Sin { magnitude: f32, steps: usize },
    Wzs { magnitude: f32, steps: usize },
}

pub struct AbsoluteContinuousDialAlgo {
    feedback_model: MR<FeedbackModel>,
}
impl AbsoluteContinuousDialAlgo {
    pub const fn new() -> Self {
        Self {
            feedback_model: MR::new(FeedbackModel::Sin {
                magnitude: 800.,
                steps: 4,
            }),
        }
    }
}

impl DialAlgorithm for AbsoluteContinuousDialAlgo {
    fn handle_feedback(
        &self,
        context: &mut Context,
        angle: f32,
        normalized_angle: f32,
        _speed: f32,
        _anti_force: f32,
        output_force: &mut f32,
    ) -> f32 {
        // 判断 angle 是否在运动范围内，如果超出运动范围，应用边界虚拟墙算法
        let profile = ACTIVE_PROFILE.get();

        let left = profile.left;
        let right = profile.right;

        let v = normalized_angle * (context.value.2 - context.value.0) + (context.value.0);

        *output_force = if angle < left {
            // 超出边界

            (angle - left) * 30000.
        } else if angle > right {
            // 超出边界

            (angle - right) * 30000.
        } else {
            // rprintln!("{}", normalized_angle);

            match self.feedback_model.get() {
                FeedbackModel::None => 0.,
                FeedbackModel::Sin { magnitude, steps } => {
                    (v * PI * 2. * 1 as f32).sin() * context.magnitude
                }
                FeedbackModel::Wzs { magnitude, steps } => {
                    ((v * PI * 2. * 1 as f32).sin() + (v * PI * 2. * 5 as f32).sin() * 0.2)
                        * magnitude
                }
            }
        };

        context.value.1 = v;

        v
    }
}

pub fn calc_point(ctx: &Context) -> f32 {
    if ctx.value.2 == ctx.value.0 {
        0.
    } else {
        (ctx.value.1 - ctx.value.0) / (ctx.value.2 - ctx.value.0)
    }
}
