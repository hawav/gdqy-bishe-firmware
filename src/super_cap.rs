use core::mem::transmute;

use bxcan::{Frame, StandardId};
use cortex_m::interrupt::free;
use nb::block;
use rtt_target::rprintln;

use crate::can::{self, CAN, CAN1};

pub fn set_power_limit(power_limit: usize) {
    unsafe {
        static mut APPLIED_POWER_LIMIT: Option<usize> = None;
        if APPLIED_POWER_LIMIT == Some(power_limit) {
            return;
        }

        rprintln!("功率设为 {}", power_limit);

        free(|cs| {
            let mut can = CAN1.borrow(cs).borrow_mut();
            let mut data = [0u8; 8];
            data[..2].copy_from_slice(&((power_limit * 100) as u16).to_be_bytes());
            let frame = Frame::new_data(StandardId::new(0x210).unwrap(), data);
            rprintln!("{:?}", frame);
            _ = block!(can.as_mut().unwrap().transmit(&frame));
        });

        APPLIED_POWER_LIMIT = Some(power_limit);
    }
}

#[derive(Debug)]
#[repr(C, packed)]
pub struct FeedbackFrame {
    in_vol: i16,
    cap_vol: i16,
    in_cur: i16,
    power_limit: i16,
}

pub static mut BOOST_FACTOR: f32 = 5500.;

pub fn feedback(data: [u8; 8]) {
    let fb: FeedbackFrame = unsafe { transmute(data) };

    let err = fb.cap_vol - 2150;
    // unsafe {
    //     BOOST_FACTOR += err as f32;
    //     rprintln!("{}", BOOST_FACTOR);
    // }

    // rprintln!("{:?}", fb);
}
