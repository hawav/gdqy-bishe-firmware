use core::{
    cell::RefCell,
    f32::consts::PI,
    sync::atomic::{AtomicBool, Ordering},
};
use cortex_m::interrupt::{free, Mutex};
use num_traits::Float;
use rtt_target::rprintln;

use crate::{
    cc::{DELTA_MOVE_SPEED, LAST_MOVE_SPEED, MOVE_SPEED_DIR},
    CH104_FRAME,
};

pub static CH104_FRAME_RECEIVED: AtomicBool = AtomicBool::new(false);

pub enum Error {
    NoNewData,
    InvalidRcFrame,
}

pub struct CH104Frame {
    pub yaw: f32,
}

static INIT: Mutex<RefCell<Option<f32>>> = Mutex::new(RefCell::new(None));

pub fn ch104_recv() -> Result<CH104Frame, Error> {
    if CH104_FRAME_RECEIVED.swap(false, Ordering::Relaxed) {
        // 处理 DR16 帧
        let dr16_frame = unsafe { CH104_FRAME.assume_init_read() };

        const YAW_OFFSET: usize = 6 + 56;

        let yaw = f32::from_le_bytes(dr16_frame[YAW_OFFSET..][..4].try_into().unwrap()) * PI / 180.;

        // const ACC_OFFSET: usize = 6 + 12;
        // let acc_x = f32::from_le_bytes(dr16_frame[ACC_OFFSET + 4 * 0..][..4].try_into().unwrap());
        // let acc_y = f32::from_le_bytes(dr16_frame[ACC_OFFSET + 4 * 1..][..4].try_into().unwrap());
        // let acc_z = f32::from_le_bytes(dr16_frame[ACC_OFFSET + 4 * 2..][..4].try_into().unwrap());

        // let x = -(acc_x + 0.03);
        // let y = -acc_y;

        // static mut SPEED_X: f32 = 0.;
        // static mut SPEED_Y: f32 = 0.;

        // static mut LAST_LAST_MOVE_SPEED: f32 = 0.;

        // unsafe {
        //     if LAST_MOVE_SPEED > 1. && LAST_MOVE_SPEED > LAST_LAST_MOVE_SPEED {
        //         SPEED_X += x;
        //         SPEED_Y += y;

        //         let angle = SPEED_Y.atan2(SPEED_X);

        //         rprintln!("{:16} {:16} {}", SPEED_X, SPEED_Y, angle * 180. / PI);
        //     } else {
        //         SPEED_X = 0.99 * SPEED_X;
        //         SPEED_Y = 0.99 * SPEED_Y;
        //     }
        //     LAST_LAST_MOVE_SPEED = LAST_MOVE_SPEED;
        // }

        // rprintln!("{:16} {:16} {:16}", acc_x, acc_y, acc_z);

        // let x = -(acc_x + 0.03);
        // let y = -acc_y;

        // static mut LAST_R: f32 = 0.;
        // static mut ACTIVE: bool = false;
        // let r = x * x + y * y;

        // unsafe {
        //     if r > 0.02 {
        //         if r < LAST_R {
        //             if !ACTIVE {
        //                 ACTIVE = true;
        //                 let angle = y.atan2(x);
        //                 if DELTA_MOVE_SPEED > 0. {
        //                     rprintln!("↓加速度");
        //                     rprintln!("{:16} {:16} {:16} {:16}", angle, x, y, acc_z);
        //                     let err = if MOVE_SPEED_DIR > angle + PI {
        //                         angle + 2. * PI - MOVE_SPEED_DIR
        //                     } else if angle > MOVE_SPEED_DIR + PI {
        //                         -(MOVE_SPEED_DIR + 2. * PI - angle)
        //                     } else {
        //                         angle - MOVE_SPEED_DIR
        //                     };
        //                     rprintln!("{} {} {}", err, MOVE_SPEED_DIR, angle);
        //                 } else {
        //                     // rprintln!("↓减速度");
        //                 }
        //             }
        //         }
        //     } else {
        //         ACTIVE = false;
        //     }

        //     LAST_R = r;
        // }

        free(|cs| {
            let mut init = INIT.borrow(cs).borrow_mut();
            if init.is_none() {
                *init = Some(yaw);
            }
        });

        Ok(CH104Frame { yaw })
    } else {
        Err(Error::NoNewData)
    }
}

pub fn wait_for_init() -> f32 {
    loop {
        if let Some(v) = free(|cs| INIT.borrow(cs).borrow().clone()) {
            return v;
        } else {
            _ = ch104_recv();
        }
    }
}

pub fn read_frame() -> CH104Frame {
    loop {
        match ch104_recv() {
            Ok(frame) => return frame,
            Err(_) => {}
        };
    }
}
