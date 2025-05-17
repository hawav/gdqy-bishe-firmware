#[derive(Clone)]
pub struct PIDController {
    pub target: f32,
    kp: f32,
    ki: f32,
    kd: f32,
    out: f32,

    min: Option<f32>,
    max: Option<f32>,

    last_err: f32,
}

impl PIDController {
    pub const fn new(kp: f32, ki: f32, target: f32, range: (Option<f32>, Option<f32>)) -> Self {
        Self {
            target,
            kp,
            ki,
            kd: 0.,
            out: 0.,
            last_err: 0.,
            min: range.0,
            max: range.1,
        }
    }

    pub fn update(&mut self, actual: f32) -> f32 {
        let err = actual - self.target;
        self.out += (err - self.last_err) * self.kp + (err * self.ki);

        if let Some(max) = self.max {
            if self.out > max {
                self.out = max;
            }
        }

        if let Some(min) = self.min {
            if self.out < min {
                self.out = min;
            }
        }

        self.last_err = err;

        self.out
    }
}
