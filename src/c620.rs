use core::sync::atomic::{AtomicUsize, Ordering};

use crate::{
    can::{self, Motor},
    motor,
};

#[derive(Debug)]
pub struct DJIFeedbackFrame {
    pub angle: u16,      // 机械角度 0~8191
    pub speed: i16,      // 转子速度 rpm
    pub current: i16,    // 扭矩电流
    pub temperature: i8, // 电机温度
}

impl From<[u8; 8]> for DJIFeedbackFrame {
    fn from(value: [u8; 8]) -> Self {
        Self {
            angle: u16::from_be_bytes(value[..2].try_into().unwrap()),
            speed: i16::from_be_bytes(value[2..4].try_into().unwrap()),
            current: i16::from_be_bytes(value[4..6].try_into().unwrap()),
            temperature: value[7] as i8,
        }
    }
}

// idx 0~7
pub fn feedback(motor: Motor, frame: DJIFeedbackFrame) {
    let force = motor::feedback(
        motor,
        frame.speed as f32,
        frame.angle as f32,
        frame.current as f32,
    );

    set_force(motor, force_limit(force));
}

const UPDATE_FLAG_DEFAULT: AtomicUsize = AtomicUsize::new(0);
const UPDATE_FLAG_GROUP_DEFAULT: [AtomicUsize; 2] = [UPDATE_FLAG_DEFAULT; 2];
static UPDATE_FLAGS: [[AtomicUsize; 2]; 2] = [UPDATE_FLAG_GROUP_DEFAULT; 2];

pub fn set_force(motor: Motor, force: i16) {
    let motor_idx = motor.c620_idx();
    assert!(motor_idx < 8);

    unsafe {
        static mut FORCE_VALUES: [[[i16; 4]; 2]; 2] = [[[0; 4]; 2]; 2];

        let group = motor_idx / 4;
        let idx_in_group = motor_idx % 4;
        let mask = 1 << idx_in_group;
        let flag = &UPDATE_FLAGS[motor.can()][group];
        let force_value = &mut FORCE_VALUES[motor.can()][group];

        let prev = flag.fetch_or(mask, Ordering::Relaxed);

        // 单个电机重复设值 或者 组内所有电机都已设值，发送
        if prev & mask != 0 || prev | mask == 0xf {
            flag.store(mask, Ordering::Relaxed);

            let mut data = [0u8; 8];

            for (i, f) in force_value.iter().enumerate() {
                data[i * 2..i * 2 + 2].copy_from_slice(&f.to_be_bytes());
            }

            _ = can::transmit(
                motor.can,
                match group {
                    0 => 0x200,
                    1 => 0x1ff,
                    _ => unreachable!(),
                },
                data,
            );
        }

        force_value[idx_in_group] = force;
    }
}

pub(crate) fn force_limit(out: f32) -> i16 {
    if out > 16384. {
        16384
    } else if out < -16384. {
        -16384
    } else {
        out as i16
    }
}
