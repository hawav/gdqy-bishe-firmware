//! 底盘控制器

use core::sync::atomic::{AtomicUsize, Ordering};

use num_traits::Float;
use rtt_target::rprintln;

use crate::motor::{self, FeedbackType};

pub static mut LAST_MOVE_SPEED: f32 = 0.;
pub static mut DELTA_MOVE_SPEED: f32 = 0.;
pub static mut MOVE_SPEED_DIR: f32 = 0.;

pub fn set_speed(x: f32, y: f32, r: f32) {
    unsafe {
        static mut X: f32 = 0.;
        static mut Y: f32 = 0.;
        static mut R: f32 = 0.;

        X = X * 0.9 + 0.1 * x;
        Y = Y * 0.9 + 0.1 * y;
        R = R * 0.9 + 0.1 * r;

        // rprintln!("x={} y={}", X, Y);

        let speed = X * X + Y * Y;
        DELTA_MOVE_SPEED = speed - LAST_MOVE_SPEED;
        LAST_MOVE_SPEED = speed;

        MOVE_SPEED_DIR = Y.atan2(X);

        let speed_fl = X + Y + R;
        let speed_fr = X - Y + R;
        let speed_rl = -X + Y + R;
        let speed_rr = -X - Y + R;

        #[cfg(not(debug_assertions))]
        {
            motor::set_target(FeedbackType::Speed, 0, speed_fl);
            motor::set_target(FeedbackType::Speed, 1, speed_fr);
            motor::set_target(FeedbackType::Speed, 2, speed_rl);
            motor::set_target(FeedbackType::Speed, 3, speed_rr);
        }
    }
}
