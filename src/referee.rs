use core::{
    cell::RefCell,
    mem::size_of,
    ptr::read_unaligned,
    sync::atomic::{AtomicU16, AtomicUsize, Ordering},
};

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
            0x0304 => {
                unsafe {
                    RC.mx = i16::from_le_bytes(buf[0..2].try_into().unwrap());
                    RC.my = -i16::from_le_bytes(buf[2..4].try_into().unwrap());
                    RC.mscroll = i16::from_le_bytes(buf[4..6].try_into().unwrap());
                    RC.key = Key(u16::from_le_bytes(buf[8..10].try_into().unwrap()));
                    // rprintln!("x={} y={} s={} key={:?}", RC.mx, RC.my, mscroll, key);
                }

                // rprintln!("x={} y={} s={} key={:?}", mx, my, mscroll, key);
                // rprintln!("{:04X?}", cmd);
                // rprintln!("{:02X?}", buf);
                return Err(());
            }
            _ => return Err(()),
        })
    }
}

static GUN_HEAT_MAX: AtomicU16 = AtomicU16::new(50);

pub fn handle_frame(cmd: Frame) {
    match cmd {
        Frame::PerformanceData(p) => {
            let pwr = level_to_power_limit(p.robot_level.into());
            super_cap::set_power_limit(pwr);
            GUN_HEAT_MAX.store(p.gun_heat_max, Ordering::Relaxed);
            // rprintln!("{:?}", p);
        }
        Frame::PowerHeatData(p) => {
            let err = p.shooter_17mm_1_barrel_heat as f32
                - (GUN_HEAT_MAX.load(Ordering::Relaxed) as f32 - 20.);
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

#[derive(Debug, Clone, Copy)]
pub struct Key(u16);

impl Key {
    fn yaxis(&self) -> f32 {
        match (self.w(), self.s()) {
            (true, true) => 0.,
            (true, false) => 1.,
            (false, true) => -1.,
            (false, false) => 0.,
        }
    }

    fn xaxis(&self) -> f32 {
        match (self.d(), self.a()) {
            (true, true) => 0.,
            (true, false) => 1.,
            (false, true) => -1.,
            (false, false) => 0.,
        }
    }

    fn zaxis(&self) -> f32 {
        match (self.e(), self.q()) {
            (true, true) => 0.,
            (true, false) => 1.,
            (false, true) => -1.,
            (false, false) => 0.,
        }
    }

    fn w(&self) -> bool {
        self.0 & (1 << 0) != 0
    }
    fn s(&self) -> bool {
        self.0 & (1 << 1) != 0
    }
    fn a(&self) -> bool {
        self.0 & (1 << 2) != 0
    }
    fn d(&self) -> bool {
        self.0 & (1 << 3) != 0
    }
    fn shift(&self) -> bool {
        self.0 & (1 << 4) != 0
    }
    fn ctrl(&self) -> bool {
        self.0 & (1 << 5) != 0
    }
    fn q(&self) -> bool {
        self.0 & (1 << 6) != 0
    }
    fn e(&self) -> bool {
        self.0 & (1 << 7) != 0
    }
    fn r(&self) -> bool {
        self.0 & (1 << 8) != 0
    }
    fn f(&self) -> bool {
        self.0 & (1 << 9) != 0
    }
    fn g(&self) -> bool {
        self.0 & (1 << 10) != 0
    }
    fn z(&self) -> bool {
        self.0 & (1 << 11) != 0
    }
    fn x(&self) -> bool {
        self.0 & (1 << 12) != 0
    }
    fn c(&self) -> bool {
        self.0 & (1 << 13) != 0
    }
    fn v(&self) -> bool {
        self.0 & (1 << 14) != 0
    }
    fn b(&self) -> bool {
        self.0 & (1 << 15) != 0
    }
}

pub struct RC {
    pub mx: i16,
    pub my: i16,
    pub mscroll: i16,
    key: Key,
}

pub static mut RC: RC = RC {
    mx: 0,
    my: 0,
    mscroll: 0,
    key: Key(0),
};
