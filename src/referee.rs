use core::{mem::size_of, ptr::read_unaligned};

use rtt_target::rprintln;

use crate::super_cap;

#[derive(Debug)]
#[repr(C, packed)]
pub struct PerformanceData {
    pub robot_id: u8,
    pub robot_level: u8,
    pub current_health: u16,
    pub max_health: u16,
    pub gun_heat_cool_rate: u16,
    pub gun_heat_max: u16,
    pub chassis_power_max: u16,
    pub power_management: u8,
}

pub enum Frame {
    PerformanceData(PerformanceData),
}

impl TryFrom<(u16, &[u8])> for Frame {
    type Error = ();

    fn try_from((cmd, buf): (u16, &[u8])) -> Result<Self, Self::Error> {
        Ok(match cmd {
            0x0201 => {
                // 确保缓冲区至少有足够的字节来读取PerformanceData结构体
                if buf.len() < size_of::<PerformanceData>() {
                    return Err(());
                }

                // 使用字节缓冲区初始化PerformanceData结构体
                let data = unsafe { read_unaligned::<PerformanceData>(buf.as_ptr() as _) };

                // 返回包含PerformanceData的Frame::PerformanceData
                Frame::PerformanceData(data)
            }
            _ => return Err(()),
        })
    }
}

pub fn handle_frame(cmd: Frame) {
    match cmd {
        Frame::PerformanceData(p) => {
            let pwr = level_to_power_limit(p.robot_level.into());
            super_cap::set_power_limit(pwr);
            rprintln!("{:?}", p);
        }
    }
}

pub fn level_to_power_limit(level: usize) -> usize {
    match level {
        1 => 45,
        2 => 50,
        3 => 55,
        4 => 60,
        5 => 65,
        6 => 70,
        7 => 75,
        8 => 80,
        9 => 90,
        10 => 100,
        _ => 100,
    }
}

#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum RxState {
    WaitForSOF,
    WaitForLenFirstByte,
    WaitForLenSecondByte,
}

pub static mut RX_STATE: RxState = RxState::WaitForSOF;

pub fn handle_single_byte_data(dat: u8) {
    let new_state = match unsafe { RX_STATE } {
        RxState::WaitForSOF => {
            if dat == 0xa5 {
                RxState::WaitForLenFirstByte
            } else {
                return;
            }
        }
        _ => {
            return;
        }
    };

    unsafe { RX_STATE = new_state }
}

pub fn reset_rx_state() {
    unsafe { RX_STATE = RxState::WaitForSOF };
}
