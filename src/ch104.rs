use core::{
    cell::RefCell,
    f32::consts::PI,
    sync::atomic::{AtomicBool, Ordering},
};

use cortex_m::interrupt::{free, Mutex};
use rtt_target::rprintln;

use crate::CH104_FRAME;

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
