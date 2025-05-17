use core::sync::atomic::Ordering;

use alloc::{format, string::String};
use cortex_m::interrupt::free;
use rtt_target::rprintln;
use weijun_dial::MR;

use crate::{
    dial_controller::{self, absolute_continuous},
    keyboard::THUMB_KEY_PRESSED,
    profile::ACTIVE_PROFILE,
    serial::u1_send,
};

#[derive(Debug, Clone)]
pub enum DialAlgo {
    AbsoluteContinuous,
    AbsoluteDiscrete,
    RelativeContinuous,
    RelativeDiscrete,
}

impl TryFrom<&str> for DialAlgo {
    type Error = ();

    fn try_from(algo: &str) -> Result<Self, Self::Error> {
        Ok(match algo {
            "ac" => Self::AbsoluteContinuous,
            "rc" => Self::RelativeContinuous,
            "ad" => Self::AbsoluteDiscrete,
            "rd" => Self::RelativeDiscrete,
            _ => {
                rprintln!("不知道 {} 是什么", algo);
                return Err(());
            }
        })
    }
}

#[derive(Debug, Clone)]
pub struct Context {
    pub name: String,
    pub value: (f32, f32, f32),
    pub algo: DialAlgo,
    pub magnitude: f32,
}

pub enum Axis {
    Main,
    Aux,
}

static CONTEXTS: MR<[Option<Context>; 2]> = MR::new([const { None }; 2]);

// Active Context 与大拇指状态有关
pub fn with_active_context<R, F: FnOnce(&mut Context) -> R>(f: F) -> Option<R> {
    free(|cs| {
        let contexts = CONTEXTS.0.borrow(cs);
        let mut contexts = contexts.borrow_mut();
        let ctx = if THUMB_KEY_PRESSED.load(Ordering::SeqCst) {
            &mut contexts[1]
        } else {
            &mut contexts[0]
        };

        ctx.as_mut().map(f)
    })
}

pub fn set_context(i: usize, ctx: Context) {
    free(|cs| {
        let contexts = CONTEXTS.0.borrow(cs);
        let mut contexts = contexts.borrow_mut();
        if let Some(old) = &contexts[i] {
            rprintln!("旧值 {:?}", old.value);
        }
        if ctx.value.0 != ctx.value.2 {
            let goto = absolute_continuous::calc_point(&ctx);
            rprintln!("新值 {:?} goto {}", ctx.value, goto);
            let profile = ACTIVE_PROFILE.get();

            dial_controller::go_to(profile.left + goto * (profile.right - profile.left));
        }

        contexts[i] = Some(ctx);
    })
}

pub fn notify(content: &str) {
    with_active_context(|ctx| u1_send(format!("*{}:{}\n", ctx.name, content).as_bytes()));
}
