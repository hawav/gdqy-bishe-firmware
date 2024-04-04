use core::{cell::RefCell, mem::size_of, ptr::read_unaligned};

use cortex_m::interrupt::{free, Mutex};
use rtt_target::rprintln;
use stm32f4xx_hal::{
    dma::{config::DmaConfig, StreamX, Transfer},
    pac::{DMA2, USART6},
    uart,
};

use crate::{super_cap, FEED_SPEED};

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

#[derive(Debug)]
#[repr(C, packed)]
pub struct PowerHeatData {
    chassis_voltage: u16,
    chassis_current: u16,
    chassis_power: f32,
    buffer_energy: u16,
    shooter_17mm_1_barrel_heat: u16,
    shooter_17mm_2_barrel_heat: u16,
    shooter_42mm_barrel_heat: u16,
}

pub enum Frame {
    PerformanceData(PerformanceData),
    PowerHeatData(PowerHeatData),
}

impl TryFrom<(u16, &[u8])> for Frame {
    type Error = ();

    fn try_from((cmd, buf): (u16, &[u8])) -> Result<Self, Self::Error> {
        Ok(match cmd {
            0x0201 => {
                // 确保缓冲区至少有足够的字节来读取PerformanceData结构体
                // rprintln!("{:?}", buf);
                if buf.len() < size_of::<PerformanceData>() {
                    return Err(());
                }

                // 使用字节缓冲区初始化PerformanceData结构体
                let data = unsafe { read_unaligned::<PerformanceData>(buf.as_ptr() as _) };

                // 返回包含PerformanceData的Frame::PerformanceData
                Frame::PerformanceData(data)
            }
            0x0202 => {
                if buf.len() != size_of::<PowerHeatData>() {
                    return Err(());
                }

                // 使用字节缓冲区初始化PerformanceData结构体
                let data = unsafe { read_unaligned::<PowerHeatData>(buf.as_ptr() as _) };

                // 返回包含PerformanceData的Frame::PerformanceData
                Frame::PowerHeatData(data)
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
            // rprintln!("{:?}", p);
        }
        Frame::PowerHeatData(p) => {
            let err = p.shooter_17mm_1_barrel_heat as f32 - 200.;
            unsafe {
                static mut LAST: f32 = 0.;
                let v = (err * 1.) + (err - LAST) * 50.;
                LAST = err;

                FEED_SPEED = FEED_SPEED - v + 1.;
                if FEED_SPEED > 3000. {
                    FEED_SPEED = 3000.;
                } else if FEED_SPEED < 0. {
                    FEED_SPEED = 0.;
                }
                // rprintln!(
                //     "HEAT={:8} FEED_SPEED={:8?}",
                //     p.shooter_17mm_1_barrel_heat as u16,
                //     FEED_SPEED
                // );
            }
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
    WaitForLenSecondByte(u8),
    WaitForData { len: usize, read: usize },
}

pub static mut RX_STATE: RxState = RxState::WaitForSOF;
static DMA: Mutex<RefCell<Option<StreamX<DMA2, 1>>>> = Mutex::new(RefCell::new(None));
pub static U6: Mutex<RefCell<Option<uart::Rx<USART6>>>> = Mutex::new(RefCell::new(None));
static mut BUF: [u8; 256] = [0u8; 256];

fn handle_single_byte_data_inner(dat: u8) -> Result<RxState, ()> {
    Ok(match unsafe { RX_STATE } {
        RxState::WaitForSOF => {
            if dat == 0xa5 {
                RxState::WaitForLenFirstByte
            } else {
                return Err(());
            }
        }
        RxState::WaitForLenFirstByte => RxState::WaitForLenSecondByte(dat),
        RxState::WaitForLenSecondByte(first) => {
            let len = u16::from_le_bytes([first, dat]) as usize;
            let len = len + 6;

            if len > 256 {
                return Err(());
            }

            RxState::WaitForData { len, read: 0 }
        }
        RxState::WaitForData { len, mut read } => {
            unsafe {
                BUF[read] = dat;
                read += 1;
                if read == len {
                    // 读完了
                    let seq = BUF[0];
                    let crc_head = BUF[1];
                    let cmd = u16::from_le_bytes(BUF[2..4].try_into().unwrap());
                    let data = &BUF[4..len - 2];
                    if let Ok(frame) = Frame::try_from((cmd, data)) {
                        handle_frame(frame);
                    }
                    RxState::WaitForSOF
                } else {
                    // 没读完
                    RxState::WaitForData { len, read }
                }
            }
        }
        _ => {
            return Err(());
        }
    })
}

pub fn handle_single_byte_data(dat: u8) {
    let new_state = match handle_single_byte_data_inner(dat) {
        Ok(new_state) => {
            // rprintln!("{:?}", new_state);
            new_state
        }
        Err(_) => RxState::WaitForSOF,
    };

    unsafe { RX_STATE = new_state }
}
