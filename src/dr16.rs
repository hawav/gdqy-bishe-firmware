use core::sync::atomic::{AtomicBool, Ordering};
use num_traits::Float;
use rtt_target::rprintln;

use crate::DR16_FRAME;

pub static DR16_FRAME_RECEIVED: AtomicBool = AtomicBool::new(false);

pub enum Error {
    NoNewData,
    InvalidRcFrame,
}

pub fn wait() -> RCFrame {
    loop {
        if let Ok(frame) = dr16_recv() {
            if frame.lx.abs() < 0.01 {
                return frame;
            } else {
                rprintln!("DR16 对齐问题");
            }
        }
    }
}

pub fn dr16_recv() -> Result<RCFrame, Error> {
    if DR16_FRAME_RECEIVED.swap(false, Ordering::Relaxed) {
        // 处理 DR16 帧
        let dr16_frame = unsafe { DR16_FRAME.assume_init_read() };

        let dr16_frame = RCFrame::try_from(&dr16_frame)?;

        // rprintln!("{:?}", dr16_frame);

        Ok(dr16_frame)
    } else {
        Err(Error::NoNewData)
    }
}

#[derive(Debug)]
pub struct RCFrame {
    pub rx: f32,
    pub ry: f32,
    pub lx: f32,
    pub ly: f32,
    pub scroll: f32,
    pub swl: Switch,
    pub swr: Switch,
    pub mx: i16,
    pub my: i16,
    pub mz: i16,
    pub ml: u8,
    pub mr: u8,
    pub key: Key,
}

impl RCFrame {
    pub fn sw(&self) -> usize {
        self.swl as usize * 3 + self.swr as usize
    }
}

#[derive(Debug)]
pub struct Key(u16);

impl Key {
    const X: f32 = 0.5;
    const Y: f32 = 0.5;
    const Z: f32 = 0.5;

    pub fn w(&self) -> bool {
        (self.0 & 1 << 0) != 0
    }

    pub fn s(&self) -> bool {
        (self.0 & 1 << 1) != 0
    }

    pub fn a(&self) -> bool {
        (self.0 & 1 << 2) != 0
    }

    pub fn d(&self) -> bool {
        (self.0 & 1 << 3) != 0
    }

    pub fn shift(&self) -> bool {
        (self.0 & 1 << 4) != 0
    }

    pub fn ctrl(&self) -> bool {
        (self.0 & 1 << 5) != 0
    }

    pub fn q(&self) -> bool {
        (self.0 & 1 << 6) != 0
    }

    pub fn e(&self) -> bool {
        (self.0 & 1 << 7) != 0
    }

    pub fn x(&self) -> f32 {
        static mut OUT: f32 = 0.;

        let now = match (self.a(), self.d()) {
            (true, true) => 0.,
            (true, false) => -Self::X,
            (false, true) => Self::X,
            (false, false) => 0.,
        };

        unsafe {
            if now.abs() > OUT.abs() {
                // 加速度
                OUT = OUT * 0.95 + now * 0.05;
            } else {
                // 减速度
                OUT = OUT * 0.5 + now * 0.5;
            }
            OUT
        }
    }

    pub fn y(&self) -> f32 {
        static mut OUT: f32 = 0.;

        let now = match (self.s(), self.w()) {
            (true, true) => 0.,
            (true, false) => -Self::Y,
            (false, true) => Self::Y,
            (false, false) => 0.,
        };

        unsafe {
            if now.abs() > OUT.abs() {
                // 加速度
                OUT = OUT * 0.95 + now * 0.05;
            } else {
                // 减速度
                OUT = OUT * 0.5 + now * 0.5;
            }
            OUT
        }
    }

    pub fn z(&self) -> f32 {
        static mut OUT: f32 = 0.;

        let now = match (self.q(), self.e()) {
            (true, true) => 0.,
            (true, false) => -Self::Z,
            (false, true) => Self::Z,
            (false, false) => 0.,
        };

        unsafe {
            if now.abs() > OUT.abs() {
                // 加速度
                OUT = OUT * 0.95 + now * 0.05;
            } else {
                // 减速度
                OUT = OUT * 0.5 + now * 0.5;
            }
            OUT
        }
    }
}

impl RCFrame {
    pub const fn default() -> Self {
        Self {
            rx: 0.,
            ry: 0.,
            lx: 0.,
            ly: 0.,
            scroll: 0.,
            swl: Switch::M,
            swr: Switch::M,
            mx: 0,
            my: 0,
            mz: 0,
            ml: 0,
            mr: 0,
            key: Key(0),
        }
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum Switch {
    H = 0,
    M = 1,
    L = 2,
}

impl TryFrom<u8> for Switch {
    type Error = Error;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Ok(match value {
            1 => Switch::H,
            3 => Switch::M,
            2 => Switch::L,
            _ => return Err(Error::InvalidRcFrame),
        })
    }
}

impl TryFrom<&[u8; 18]> for RCFrame {
    type Error = Error;

    fn try_from(buf: &[u8; 18]) -> Result<Self, Self::Error> {
        let rx = (buf[0] as u16 | ((buf[1] as u16) << 8)) & 0x7ff;
        let ry = ((buf[1] as u16) >> 3 | ((buf[2] as u16) << 5)) & 0x7ff;
        let lx = ((buf[2] as u16) >> 6 | ((buf[3] as u16) << 2) | (buf[4] as u16) << 10) & 0x7ff;
        let ly = ((buf[4] as u16) >> 1 | ((buf[5] as u16) << 7)) & 0x7ff;

        for v in [rx, ry, lx, ly].into_iter() {
            if v < 364 || v > 1684 {
                return Err(Error::InvalidRcFrame);
            }
        }

        let swl = Switch::try_from(buf[5] >> 6)?;
        let swr = Switch::try_from((buf[5] >> 4) & 3)?;

        let scroll = (buf[16] as u16 | (buf[17] as u16) << 8) & 0x7ff;

        let mx = i16::from_le_bytes(buf[6..8].try_into().unwrap());
        let my = i16::from_le_bytes(buf[8..10].try_into().unwrap());
        let mz = i16::from_le_bytes(buf[10..12].try_into().unwrap());
        let ml = buf[12];
        let mr = buf[13];
        let key = Key(u16::from_le_bytes(buf[14..16].try_into().unwrap()));

        Ok(Self {
            rx: (rx as f32 - 1024.) / 660.,
            ry: (ry as f32 - 1024.) / 660.,
            lx: (lx as f32 - 1024.) / 660.,
            ly: (ly as f32 - 1024.) / 660.,
            scroll: (scroll as f32 - 1024.) / 660.,
            swl,
            swr,
            mx,
            my,
            mz,
            ml,
            mr,
            key,
        })
    }
}

#[derive(Debug)]
pub struct ParseRCFrameError;
