//! 底盘控制器

use crate::motor::{self, FeedbackType};

pub fn set_speed(x: f32, y: f32, r: f32) {
    unsafe {
        static mut X: f32 = 0.;
        static mut Y: f32 = 0.;

        X = X * 0.9 + 0.1 * x;
        Y = Y * 0.9 + 0.1 * y;

        let speed_fl = X + Y + r;
        let speed_fr = X - Y + r;
        let speed_rl = -X + Y + r;
        let speed_rr = -X - Y + r;

        #[cfg(not(debug_assertions))]
        {
            motor::set_target(FeedbackType::Speed, 0, speed_fl);
            motor::set_target(FeedbackType::Speed, 1, speed_fr);
            motor::set_target(FeedbackType::Speed, 2, speed_rl);
            motor::set_target(FeedbackType::Speed, 3, speed_rr);
        }
    }
}
