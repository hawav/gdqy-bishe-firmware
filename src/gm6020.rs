use core::{
    cell::RefCell,
    f32::consts::PI,
    sync::atomic::{AtomicI32, AtomicIsize, AtomicUsize, Ordering},
};

use alloc::format;
use cortex_m::interrupt::{free, Mutex};
use num_traits::Float;
use rtt_target::rprintln;
use weijun_dial::MR;

use crate::{
    c620::DJIFeedbackFrame,
    can::{self, Motor},
    dial_controller::{get_state, DIAL_CONTROLLER},
    serial::u1_send,
};

static ROUND: AtomicIsize = AtomicIsize::new(0);
pub static NUM_OF_GEARS: AtomicUsize = AtomicUsize::new(1);
pub static mut ANGLE: f32 = 0.;

pub static PHYSICAL_POSITION: MR<f32> = MR::new(0.);
pub static ACTUAL_POSITION: Mutex<RefCell<f32>> = Mutex::new(RefCell::new(0.));
pub static LOGICAL_OFFSET: Mutex<RefCell<f32>> = Mutex::new(RefCell::new(0.));

pub fn set_logical_offset(v: f32) {
    free(|cs| *LOGICAL_OFFSET.borrow(cs).borrow_mut() = v)
}

pub fn load_logical_offset() -> f32 {
    free(|cs| *LOGICAL_OFFSET.borrow(cs).borrow())
}

fn set_actual_position(v: f32) {
    free(|cs| *ACTUAL_POSITION.borrow(cs).borrow_mut() = v)
}

pub fn load_actual_position() -> f32 {
    free(|cs| *ACTUAL_POSITION.borrow(cs).borrow())
}

// idx 0~2
pub fn feedback(motor: Motor, frame: DJIFeedbackFrame) {
    const HALF: u16 = 4096;
    static mut LAST_POS: Option<u16> = None;
    let pos = 8191 - frame.angle;
    PHYSICAL_POSITION.set(frame.angle as f32 / 8192.); // 反馈角度方向不利于算法实现，请不要妄图重构。

    if let Some(last_pos) = unsafe { LAST_POS.replace(pos) } {
        if pos + HALF < last_pos {
            // 从大端溢出回到0
            ROUND.fetch_add(1, Ordering::SeqCst);
        }
        if last_pos + HALF < pos {
            // 从小端移除跑到最大值
            ROUND.fetch_sub(1, Ordering::SeqCst);
        }
    } else {
        if pos > HALF {
            // 初始位置大于半圈，认为在负位置
            ROUND.fetch_sub(1, Ordering::SeqCst);
        }
    }

    let angle = ROUND.load(Ordering::SeqCst) as f32 * 2. * HALF as f32 + pos as f32;
    let actual_position = angle / 8192. * NUM_OF_GEARS.load(Ordering::SeqCst) as f32; // 0~1 表示一个档位
    set_actual_position(actual_position);
    let logical_offset = load_logical_offset();
    let angle = actual_position + logical_offset; // 允许动态零点

    let force = DIAL_CONTROLLER.on_motor_feedback(angle, frame.speed as f32, frame.current as f32);
    set_force(motor, force_limit(force));

    unsafe {
        static mut COUNTER: usize = 0;
        if COUNTER == 0 {
            // u1_send(format!("p:{:.4}\n", angle).as_bytes());
            u1_send(format!("s:{}\n", get_state()).as_bytes());
            COUNTER = 20;
        }
        COUNTER -= 1;
    }

    return;

    let has_force_exceed = frame.current.abs() > 500;
    let is_user_holding = has_force_exceed;
    let is_motor_moved = frame.speed.abs() > 2;
    rprintln!("{}", is_motor_moved);

    // motor::set_target(FeedbackType::Angle, 8, target);

    // let force = -motor::feedback(motor, frame.speed as f32, angle, angle as f32);
    // let force = if is_user_holding {
    //     let max = MAX.load(Ordering::SeqCst) as f32;
    //     let min = MIN.load(Ordering::SeqCst) as f32;
    //     // rprintln!("{} {}", angle, ROUND.load(Ordering::SeqCst));
    //     unsafe {
    //         ANGLE = angle;
    //     }

    //     if angle >= max {
    //         (angle - max) * 3000.
    //     } else if angle <= min {
    //         (angle - min) * 3000.
    //     } else {
    //         let x = angle * PI * 2.;

    //         // 正弦波
    //         // let v = x.sin();

    //         // 五指山
    //         // let v = (x).sin() + (5. * x).sin() * 1.;

    //         // 五指山削弱版
    //         let v = (x).sin() + (5. * x).sin() * 0.5;

    //         // 慢进快出
    //         // let v = (x).sin() + (2. * x + PI / 2.).sin() * 0.5;

    //         // let v = if (x * 5.).round() as isize % 2 != 0 {
    //         //     1.
    //         // } else {
    //         //     0.
    //         // } + x.sin();

    //         v * 1000.
    //     }
    // } else {
    //     0.
    // };

    // rprintln!("{} to {} f={}", angle, target, force);

    // free(|cs| {
    //     let mut u1 = U1_TX_TRANSFER.borrow(cs).borrow_mut();
    //     u1.as_mut().unwrap().write_str(&format!("p:{}\n", angle))
    // });
    // 50Hz 上报率

    // let mut force = force;
    // unsafe {
    //     static mut t: usize = 0;
    //     t += 1;
    //     let magnitude = ((t as f32 / 1000. * 2. * PI * 0.5).sin() * 100.).max(0.); // 低频调幅
    //     force += magnitude * (t as f32 * 0.5).sin(); // 高频共振波
    // }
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

            _ = can::transmit(motor.can, 0x1fe, data);
        }

        // rprintln!("f={}", force);

        FORCE_VALUE[motor_idx] = force;
    }
}

pub(crate) fn force_limit(out: f32) -> i16 {
    const MAX_FORCE: f32 = 3000.;
    (if out > MAX_FORCE {
        MAX_FORCE
    } else if out < -MAX_FORCE {
        -MAX_FORCE
    } else {
        out
    }) as i16
}
