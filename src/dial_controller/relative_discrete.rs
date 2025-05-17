use alloc::format;
use core::{
    f32::consts::PI,
    sync::atomic::{AtomicUsize, Ordering},
};
use cortex_m::interrupt::free;
use num_traits::Float;
use rtt_target::rprintln;
use weijun_dial::MR;

use crate::{context::Context, serial::u1_send};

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
    value: MR<(i32, i32, i32)>,
    zero: MR<f32>,
}

impl RelativeDiscreteDialAlgo {
    pub const fn new() -> Self {
        Self {
            state: MR::new(DialControllerState::home()),
            value: MR::new((0, 0, 1)),
            zero: MR::new(0.),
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
        output_force: &mut f32,
    ) -> f32 {
        let magnitude = 1500.;
        let steps = 10;
        let pos = angle * steps as f32;

        // let step_len = 1 / steps;
        let zero = self.zero.get();
        // let zero = 0.;
        let (min, v, max) = self.value.get();
        rprintln!("{:.2} {:.2} {:.2}", pos, zero, v);
        u1_send(format!("*docs:p{}\n", v).as_bytes());
        // static T: AtomicUsize = AtomicUsize::new(0);
        // let t = T.fetch_add(1, Ordering::SeqCst) as f32 / 1000.;

        let (min, now, max) = self.value.get();
        // let offset = angle - 0.5;

        // // 现在所处虚拟位置
        // let now = v as f32 * step_len;

        if pos > (now as f32 - zero) + 0.5 {
            // +1
            self.value.set((min, v + 1, max));
        } else if pos < (now as f32 - zero) - 0.5 {
            // -1
            self.value.set((min, v - 1, max));
        }

        // 零点追上它
        self.zero.set(zero + (now as f32 - zero) * 0.002);
        // if delta.abs() > 0.03 {
        //     let new = now + delta * 0.005;
        //     // let new = if new < min {
        //     //     min
        //     // } else if new > max {
        //     //     max
        //     // } else {
        //     //     new
        //     // };
        //     self.value.set((min, new, max));
        //     rprintln!("{:.2}", new);
        // }

        ((pos + zero) * PI * 2.).sin() * magnitude
    }
}
