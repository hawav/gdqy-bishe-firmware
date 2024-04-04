//! 达妙电机

use core::{
    f32::consts::PI,
    sync::atomic::{AtomicU16, Ordering},
};

use bxcan::{Frame, StandardId};
use cortex_m::interrupt::free;
use nb::block;
use rtt_target::rprintln;

use crate::{can::Motor, CAN1};

const MOTOR_ID: u16 = 0x20c;

pub fn set_speed(speed: f32) {
    const LIMIT: f32 = 3.;

    let speed = if speed > LIMIT {
        LIMIT
    } else if speed < -LIMIT {
        -LIMIT
    } else {
        speed
    };

    let mut data = [0u8; 4];
    data[..4].copy_from_slice(&speed.to_le_bytes());

    // rprintln!("DMSPEED {}", speed);

    free(|cs| {
        _ = CAN1
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&Frame::new_data(StandardId::new(MOTOR_ID).unwrap(), data));
    });
}

pub fn set_zero() {
    free(|cs| {
        _ = block!(CAN1
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&Frame::new_data(
                StandardId::new(0x20c).unwrap(),
                [0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe],
            )));
    });
}

pub fn set_pos(new_pos: f32, vel: f32) {
    let mut data = [0u8; 8];
    data[..4].copy_from_slice(&new_pos.to_le_bytes());
    data[4..].copy_from_slice(&vel.to_le_bytes());

    free(|cs| {
        _ = CAN1
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&Frame::new_data(StandardId::new(0x101).unwrap(), data));
    });
}

pub fn init() {
    free(|cs| {
        _ = block!(CAN1
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&Frame::new_data(
                StandardId::new(MOTOR_ID).unwrap(),
                [0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc],
            )));
    });
}

static INIT: AtomicU16 = AtomicU16::new(0);

static ANGLE: AtomicU16 = AtomicU16::new(0);

pub fn angle() -> u16 {
    let angle = ANGLE.load(Ordering::Relaxed);
    angle
}

pub fn feedback(motor: Motor, frame: DMFeedbackFrame) {
    _ = INIT.compare_exchange(0, frame.pos(), Ordering::Relaxed, Ordering::Relaxed);
    rprintln!("{}", frame.pos());
    if let Some(err) = frame.err() {
        init();
        rprintln!("{:?}", err);
    }
    ANGLE.store(frame.pos(), Ordering::Relaxed);
}

pub fn wait_for_init() -> u16 {
    init();

    loop {
        let v = INIT.load(Ordering::Relaxed);
        if v != 0 {
            return v;
        } else {
            init();
        }
    }
}

pub struct DMFeedbackFrame {
    dat: [u8; 8],
}

#[derive(Debug)]
pub enum Err {
    OverPressure = 0x08,
    UnderPressure = 0x09,
    OverCurrent = 0x0A,
    MOSOverTemp = 0x0B,
    MotorCoilOverTemp = 0x0C,
    CommunicationLost = 0x0D,
    Overload = 0x0E,
}

impl TryFrom<u8> for Err {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Ok(match value {
            0x08 => Err::OverPressure,
            0x09 => Err::UnderPressure,
            0x0A => Err::OverCurrent,
            0x0B => Err::MOSOverTemp,
            0x0C => Err::MotorCoilOverTemp,
            0x0D => Err::CommunicationLost,
            0x0E => Err::Overload,
            _ => return Err(()), // 不匹配时直接返回 Err
        })
    }
}

impl DMFeedbackFrame {
    pub fn new(dat: [u8; 8]) -> Self {
        Self { dat }
    }

    pub fn id(&self) -> u8 {
        self.dat[0] & 0xf
    }

    pub fn pos(&self) -> u16 {
        u16::from_be_bytes(self.dat[1..3].try_into().unwrap())
    }

    pub fn err(&self) -> Option<Err> {
        Err::try_from(self.dat[0] >> 4).ok()
    }
}
