use core::{
    cell::RefCell,
    ops::{Deref, DerefMut},
    sync::atomic::{AtomicBool, Ordering},
};

use bxcan::{Can, Frame, StandardId};
use cortex_m::interrupt::{free, Mutex};
use rtt_target::{rprint, rprintln};
use stm32f4xx_hal::{interrupt, pac};

use crate::{
    c620::{self, DJIFeedbackFrame},
    dm::{self, DMFeedbackFrame},
    gm6020,
    motor::MOTOR_COUNT_FOR_ONE_CAN,
    super_cap,
};

pub static CAN1: Mutex<RefCell<Option<bxcan::Can<stm32f4xx_hal::can::Can<pac::CAN1>>>>> =
    Mutex::new(RefCell::new(None));
pub static CAN2: Mutex<RefCell<Option<bxcan::Can<stm32f4xx_hal::can::Can<pac::CAN2>>>>> =
    Mutex::new(RefCell::new(None));

#[derive(Debug)]
pub enum Error {
    UnknownId(u16),
}

#[derive(Debug, Clone, Copy)]
pub enum MotorIdx {
    C620(usize), // 0~7
    GM6020(usize),
    DM, // 0~2
}

#[derive(Debug, Clone, Copy)]
pub struct Motor {
    pub can: CAN,
    can_id: u16,
}

impl Motor {
    pub fn linear_idx(&self) -> usize {
        let module_idx = self.module_idx();

        let idx = match module_idx {
            MotorIdx::C620(idx) => idx,
            MotorIdx::GM6020(idx) => idx + 8,
            MotorIdx::DM => 11,
        };

        let idx = match self.can {
            CAN::CAN1 => idx,
            CAN::CAN2 => idx + MOTOR_COUNT_FOR_ONE_CAN * 1,
        };

        idx
    }

    pub fn c620_idx(&self) -> usize {
        match self.module_idx() {
            MotorIdx::C620(idx) => idx,
            _ => panic!("这不是 C620 的电机"),
        }
    }

    pub fn gm6020_idx(&self) -> usize {
        match self.module_idx() {
            MotorIdx::GM6020(idx) => idx,
            _ => panic!("这不是 C620 的电机"),
        }
    }

    pub fn module_idx(&self) -> MotorIdx {
        let idx = match self.can_id {
            id if id >= 0x201 && id <= 0x208 => MotorIdx::C620(id as usize - 0x201),
            id if id >= 0x209 && id <= 0x20b => MotorIdx::GM6020(id as usize - 0x209),
            id if id == 0 => MotorIdx::DM,
            _ => unreachable!(),
        };
        idx
    }

    pub fn can(&self) -> usize {
        match self.can {
            CAN::CAN1 => 0,
            CAN::CAN2 => 1,
        }
    }
}

impl TryFrom<(CAN, u16)> for Motor {
    type Error = Error;

    fn try_from((can, id): (CAN, u16)) -> Result<Self, Self::Error> {
        if id >= 0x201 && id <= 0x20b {
            Ok(Self { can, can_id: id })
        } else if id == 0 {
            Ok(Self { can, can_id: id })
        } else {
            Err(Error::UnknownId(id))
        }
    }
}

const OFFLINE: AtomicBool = AtomicBool::new(false);
static ONLINE_FLAGS: [AtomicBool; MOTOR_COUNT_FOR_ONE_CAN * 2] =
    [OFFLINE; MOTOR_COUNT_FOR_ONE_CAN * 2];

pub fn handle_frame(can: CAN, frame: Frame) -> Result<(), Error> {
    let id = match frame.id() {
        bxcan::Id::Standard(id) => id.as_raw(),
        bxcan::Id::Extended(_) => unimplemented!(),
    };

    match id {
        0x211 => {
            // 超级电容反馈帧
            let data: [u8; 8] = (&frame.data().unwrap()[..]).try_into().unwrap();
            super_cap::feedback(data);
        }
        _ => {
            // rprintln!("{:?} {:?}", can, frame.id());

            let motor = Motor::try_from((can, id))?;

            if !ONLINE_FLAGS[motor.linear_idx()].swap(true, Ordering::Relaxed) {
                rprint!("{} 号电机 ", motor.linear_idx());

                match motor.module_idx() {
                    MotorIdx::C620(idx) => {
                        rprintln!("C620 {} 号电机已连接", idx + 1);
                    }
                    MotorIdx::GM6020(idx) => {
                        rprintln!("GM6020 {} 号电机已连接", idx + 1);
                    }
                    MotorIdx::DM => {
                        rprintln!("达妙电机已连接")
                    }
                }
            }

            match motor.module_idx() {
                MotorIdx::C620(idx) => {
                    let data: [u8; 8] = (&frame.data().unwrap()[..]).try_into().unwrap();
                    c620::feedback(motor, DJIFeedbackFrame::from(data));
                }
                MotorIdx::GM6020(idx) => {
                    let data: [u8; 8] = (&frame.data().unwrap()[..]).try_into().unwrap();
                    gm6020::feedback(motor, DJIFeedbackFrame::from(data));
                }
                MotorIdx::DM => {
                    let data: [u8; 8] = (&frame.data().unwrap()[..]).try_into().unwrap();
                    dm::feedback(motor, DMFeedbackFrame::new(data));
                }
                _ => unreachable!(),
            }
        }
    }

    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CAN {
    CAN1,
    CAN2,
}

#[interrupt]
fn CAN1_RX0() {
    // rprintln!("CAN1 中断");
    while let Ok(frame) = free(|cs| CAN1.borrow(cs).borrow_mut().as_mut().unwrap().receive()) {
        if let Err(err) = handle_frame(CAN::CAN1, frame) {
            // rprintln!("{:?}", err);
        }
    }
}

#[interrupt]
fn CAN2_RX0() {
    while let Ok(frame) = free(|cs| CAN2.borrow(cs).borrow_mut().as_mut().unwrap().receive()) {
        if let Err(err) = handle_frame(CAN::CAN2, frame) {
            // rprintln!("{:?}", err);
        }
    }
}

pub fn transmit(
    can: CAN,
    id: u16,
    data: [u8; 8],
) -> Result<bxcan::TransmitStatus, nb::Error<core::convert::Infallible>> {
    let frame = Frame::new_data(StandardId::new(id).unwrap(), data);

    free(|cs| match can {
        CAN::CAN1 => CAN1
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&frame),
        CAN::CAN2 => CAN2
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .transmit(&frame),
    })
}
