use rtt_target::rprintln;
use weijun_dial::MR;

use crate::context::Context;

use super::DialAlgorithm;

pub struct RelativeContinuousDialAlgo {
    value: MR<(f32, f32, f32)>,
}

impl RelativeContinuousDialAlgo {
    pub const fn new() -> Self {
        Self {
            value: MR::new((0., 0., 1.)),
        }
    }
}

impl DialAlgorithm for RelativeContinuousDialAlgo {
    fn handle_feedback(
        &self,
        context: &mut Context,
        angle: f32,
        normalized_angle: f32,
        speed: f32,
        anti_force: f32,
        output_force: &mut f32,
    ) -> f32 {
        let (min, now, max) = self.value.get();
        let delta = angle;
        if delta.abs() > 0.03 {
            let new = now + delta * 0.005;
            let new = if new < min {
                min
            } else if new > max {
                max
            } else {
                new
            };
            self.value.set((min, new, max));
            // rprintln!("{:.2}", new);
        }

        delta * 10000.
    }
}
