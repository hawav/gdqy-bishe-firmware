use core::sync::atomic::{AtomicUsize, Ordering};

use rtt_target::rprintln;

use crate::{
    c620::DJIFeedbackFrame,
    can::{self, Motor},
    motor::{self},
};

// idx 0~2
pub fn feedback(motor: Motor, frame: DJIFeedbackFrame) {
    // rprintln!("{:?}", frame);

    let force = motor::feedback(
        motor,
        frame.speed as f32,
        frame.angle as f32,
        frame.current as f32,
    );

    set_force(motor, force_limit(force));
}

const UPDATE_FLAG_DEFAULT: AtomicUsize = AtomicUsize::new(0);
static UPDATE_FLAG: [AtomicUsize; 2] = [UPDATE_FLAG_DEFAULT; 2];

pub fn set_force(motor: Motor, force: i16) {
    let motor_idx = motor.gm6020_idx();
    assert!(motor_idx < 3);

    let update_flag = &UPDATE_FLAG[motor.can()];

    unsafe {
        static mut FORCE_VALUE: [i16; 3] = [0; 3];

        assert!(motor_idx < 3);

        let mask = 1 << motor_idx;

        let prev = update_flag.fetch_or(mask, Ordering::Relaxed);

        // 单个电机重复设值 或者 组内所有电机都已设值，发送
        if prev & mask != 0 || prev | mask == 0xf {
            update_flag.store(mask, Ordering::Relaxed);

            let mut data = [0u8; 8];

            for (i, f) in FORCE_VALUE.iter().enumerate() {
                data[i * 2..i * 2 + 2].copy_from_slice(&f.to_be_bytes());
            }

            _ = can::transmit(motor.can, 0x2ff, data);
        }

        FORCE_VALUE[motor_idx] = force;
    }
}

pub(crate) fn force_limit(out: f32) -> i16 {
    if out > 30000. {
        30000
    } else if out < -30000. {
        -30000
    } else {
        out as i16
    }
}
