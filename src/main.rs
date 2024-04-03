#![no_std]
#![no_main]

pub mod c620;
pub mod can;
pub mod cc;
pub mod ch104;
pub mod dm;
pub mod dr16;
pub mod gm6020;
pub mod motor;
mod referee;
pub mod super_cap;

use core::{cell::RefCell, f32::consts::PI, mem::MaybeUninit, sync::atomic::Ordering};

use ch104::CH104_FRAME_RECEIVED;
use cortex_m::interrupt::{free, Mutex};
use cortex_m_rt::entry;
use dr16::{Switch, DR16_FRAME_RECEIVED};
use hal::{
    can::CanExt,
    dma::{config::DmaConfig, DmaFlag, StreamsTuple, Transfer},
    gpio::GpioExt,
    interrupt,
    pac::{self, USART6},
    prelude::*,
    rcc::RccExt,
    timer::{self, Channel, Channel3},
    uart,
};
use nb::block;
use num_traits::Signed;
use panic_rtt_target as _;
use referee::RxState;
use rtt_target::{rprintln, rtt_init_print};
use stm32f4xx_hal as hal;

use crate::{
    can::{CAN1, CAN2},
    ch104::ch104_recv,
    dr16::{dr16_recv, RCFrame},
    motor::FeedbackType,
    referee::Frame,
};

#[allow(unused_imports)]
use num_traits::float::Float;

static U6: Mutex<RefCell<Option<uart::Rx<USART6>>>> = Mutex::new(RefCell::new(None));
static U1_RX_TRANSFER: Mutex<
    RefCell<
        Option<
            Transfer<
                stm32f4xx_hal::dma::StreamX<pac::DMA2, 5>,
                4,
                uart::Rx<pac::USART1>,
                stm32f4xx_hal::dma::PeripheralToMemory,
                &mut [u8; 82],
            >,
        >,
    >,
> = Mutex::new(RefCell::new(None));

static U3_RX_TRANSFER: Mutex<
    RefCell<
        Option<
            Transfer<
                stm32f4xx_hal::dma::StreamX<pac::DMA1, 1>,
                4,
                uart::Rx<pac::USART3>,
                stm32f4xx_hal::dma::PeripheralToMemory,
                &mut [u8; 18],
            >,
        >,
    >,
> = Mutex::new(RefCell::new(None));

static mut DR16_FRAME: MaybeUninit<[u8; 18]> = MaybeUninit::uninit();
static mut CH104_FRAME: MaybeUninit<[u8; 82]> = MaybeUninit::uninit();

#[entry]
fn main() -> ! {
    rtt_init_print!();

    let (dp, cp) = (
        pac::Peripherals::take().unwrap(),
        cortex_m::peripheral::Peripherals::take().unwrap(),
    );

    let rcc = dp.RCC.constrain();
    let clocks = rcc.cfgr.use_hse(12.MHz()).sysclk(168.MHz()).freeze();

    let mut delay = cp.SYST.delay(&clocks);

    let pa = dp.GPIOA.split();
    let pb = dp.GPIOB.split();
    let pc = dp.GPIOC.split();
    let pd = dp.GPIOD.split();
    let pe = dp.GPIOE.split();
    let pf = dp.GPIOF.split();
    let pg = dp.GPIOG.split();
    let ph = dp.GPIOH.split();
    let pi = dp.GPIOI.split();

    let dma1 = StreamsTuple::new(dp.DMA1);
    let dma2 = StreamsTuple::new(dp.DMA2);

    // 裁判系统串口
    {
        let mut u6 = dp
            .USART6
            .rx(
                pg.pg9,
                uart::Config::default()
                    .baudrate(115200.bps())
                    .wordlength_8()
                    .parity_none()
                    .stopbits(uart::config::StopBits::STOP1)
                    .dma(uart::config::DmaConfig::Rx),
                &clocks,
            )
            .unwrap();

        u6.listen_idle();
        u6.listen();

        free(|cs| *U6.borrow(cs).borrow_mut() = Some(u6));

        // let mut dma = dma2.1;

        // loop {
        //     // 对齐帧头
        //     let head = loop {
        //         let head = block!(u6.read());
        //         if head == Ok(0xa5) {
        //             break head;
        //         }
        //     };
        //     let b1 = block!(u6.read()).unwrap();
        //     let b2 = block!(u6.read()).unwrap();
        //     let len = u16::from_le_bytes([b1, b2]) as usize;
        //     let len = len + 6;
        //     if len < 256 {
        //         rprintln!("数据帧 data 长度={}", len);
        //         static mut BUF: [u8; 256] = [0u8; 256];

        //         let mut rx_transfer = Transfer::init_peripheral_to_memory(
        //             dma,
        //             u6,
        //             unsafe { &mut BUF[..len] },
        //             None,
        //             DmaConfig::default()
        //                 .memory_increment(true)
        //                 .fifo_enable(true)
        //                 .transfer_complete_interrupt(true),
        //         );

        //         rx_transfer.start(|_| {});

        //         rx_transfer.wait();

        //         unsafe {
        //             let seq = BUF[0];
        //             let crc_head = BUF[1];
        //             let cmd = u16::from_le_bytes(BUF[2..4].try_into().unwrap());
        //             let data = &BUF[4..len - 2];

        //             match Frame::try_from((cmd, data)) {
        //                 Ok(f) => referee::handle_frame(f),
        //                 Err(err) => rprintln!("{:?}", err),
        //             };
        //         }

        //         (dma, u6, _, _) = rx_transfer.release();
        //     }
        // }
    }

    {
        let mut u1 = dp
            .USART1
            .rx::<u8>(
                pb.pb7,
                uart::Config::default()
                    .baudrate(115200.bps())
                    .wordlength_8()
                    .parity_none()
                    .stopbits(uart::config::StopBits::STOP1)
                    .dma(uart::config::DmaConfig::Rx),
                &clocks,
            )
            .unwrap();

        u1.listen_idle();

        pac::NVIC::unpend(interrupt::DMA2_STREAM5);
        unsafe { pac::NVIC::unmask(interrupt::DMA2_STREAM5) };

        pac::NVIC::unpend(interrupt::USART1);
        unsafe { pac::NVIC::unmask(interrupt::USART1) };

        let mut rx_transfer = Transfer::init_peripheral_to_memory(
            dma2.5,
            u1,
            unsafe { CH104_FRAME.assume_init_mut() },
            None,
            DmaConfig::default()
                .memory_increment(true)
                .fifo_enable(true)
                .transfer_complete_interrupt(true),
        );

        rx_transfer.start(|_| {});

        free(|cs| {
            *U1_RX_TRANSFER.borrow(cs).borrow_mut() = Some(rx_transfer);
        });
    }

    {
        let mut u3 = dp
            .USART3
            .rx::<u8>(
                pc.pc11,
                uart::Config::default()
                    .baudrate(100_000.bps())
                    .wordlength_9()
                    .parity_even()
                    .stopbits(uart::config::StopBits::STOP1)
                    .dma(uart::config::DmaConfig::Rx),
                &clocks,
            )
            .unwrap();

        u3.listen_idle();

        pac::NVIC::unpend(interrupt::DMA1_STREAM1);
        unsafe { pac::NVIC::unmask(interrupt::DMA1_STREAM1) };

        pac::NVIC::unpend(interrupt::USART3);
        unsafe { pac::NVIC::unmask(interrupt::USART3) };

        let mut rx_transfer = Transfer::init_peripheral_to_memory(
            dma1.1,
            u3,
            unsafe { DR16_FRAME.assume_init_mut() },
            None,
            DmaConfig::default()
                .memory_increment(true)
                .fifo_enable(true)
                .transfer_complete_interrupt(true),
        );

        rx_transfer.start(|_| {});

        free(|cs| {
            *U3_RX_TRANSFER.borrow(cs).borrow_mut() = Some(rx_transfer);
        });
    }

    {
        let rx = pd.pd0;
        let tx = pd.pd1;

        let can = dp.CAN1.can((tx, rx));

        let mut can = bxcan::Can::builder(can).set_bit_timing(0x001a0002).enable();

        can.modify_filters()
            .set_split(1)
            .clear()
            .enable_bank(0, bxcan::Fifo::Fifo0, bxcan::filter::Mask32::accept_all())
            .slave_filters()
            .clear()
            .enable_bank(1, bxcan::Fifo::Fifo0, bxcan::filter::Mask32::accept_all());

        can.enable_interrupt(bxcan::Interrupt::Fifo0MessagePending);

        free(|cs| {
            *CAN1.borrow(cs).borrow_mut() = Some(can);
        });

        pac::NVIC::unpend(interrupt::CAN1_RX0);
        unsafe { pac::NVIC::unmask(interrupt::CAN1_RX0) };

        // loop {
        //     block!(can.transmit(&Frame::new_data(StandardId::new(0x200).unwrap(), [0x10; 8])))
        //         .unwrap();
        //     rprintln!("OK");
        // }
    };

    {
        let rx = pb.pb5;
        let tx = pb.pb6;

        let can = dp.CAN2.can((tx, rx));

        let mut can = bxcan::Can::builder(can).set_bit_timing(0x001a0002).enable();

        can.enable_interrupt(bxcan::Interrupt::Fifo0MessagePending);

        free(|cs| {
            *CAN2.borrow(cs).borrow_mut() = Some(can);
        });

        pac::NVIC::unpend(interrupt::CAN2_RX0);
        unsafe { pac::NVIC::unmask(interrupt::CAN2_RX0) };
    };

    static mut RCFRAME: RCFrame = RCFrame::default();
    unsafe { RCFRAME = dr16::wait() };

    // delay.delay_ms(1500);

    // 达妙电机初始弧度
    let dm_init = dm::wait_for_init();
    // dm::set_zero();
    rprintln!("dm_init {}", dm_init);

    // 陀螺仪初始转向弧度
    let ch104_init = ch104::wait_for_init();
    rprintln!("ch104 init {}", ch104_init);

    // delay.delay_ms(100);

    // dm::set_pos(0., 1.);

    // delay.delay_ms(1500);

    // loop {
    //     dm::set_pos(0.);

    //     delay.delay_ms(1000);

    //     dm::set_pos(PI);

    //     delay.delay_ms(1000);
    // }

    // let mut offset = -PI / 2.;

    // 正数左转，负数右转
    // loop {
    //     dm::set_pos(0.);

    // delay.delay_ms(3000);

    // dm::set_pos(offset + PI);

    // delay.delay_ms(3000);

    // dm::set_pos(offset + 2. * PI);

    // delay.delay_ms(5000);
    // }

    // dm::set_pos(0.);

    // delay.delay_ms(5000);

    // offset -> 0.
    // let offset = ch104::read_frame().yaw;
    // rprintln!("{} -> 0.", offset);

    // loop {
    //     speed::set_target(0, 200.);
    //     // c620::set_force(Motor::try_from((CAN::CAN2, 0x201)).unwrap(), 300);
    // }

    static mut YAW: f32 = 0.;
    static mut YAW_MANUAL: f32 = 0.;

    static mut S: f32 = 0.;
    unsafe { S = motor::wait_for_init(21) };

    let mut buzzer = dp.TIM4.pwm_hz(Channel3::new(pd.pd14), 3.kHz(), &clocks);
    buzzer.set_polarity(timer::Channel::C3, timer::Polarity::ActiveHigh);
    buzzer.set_duty(timer::Channel::C3, buzzer.get_max_duty() / 2);
    // buzzer.enable(Channel::C3);

    let mut target_yaw = 0.;

    loop {
        let mut dm_speed = 0.;

        let dr16_result = dr16_recv();
        if let Ok(rc) = dr16_result.as_ref() {
            // 目标航向
            target_yaw += -(rc.lx + (rc.mx as f32) / 100.) * 0.05;

            // 摩擦轮
            if rc.swr == Switch::L || rc.ml != 0 || rc.mr != 0 {
                motor::set_target(FeedbackType::Speed, 12, 7500.);
                motor::set_target(FeedbackType::Speed, 13, -7500.);
            } else {
                motor::set_target(FeedbackType::Speed, 12, 0.);
                motor::set_target(FeedbackType::Speed, 13, 0.);
            }

            // 供弹
            if rc.swr == Switch::L || rc.ml != 0 {
                motor::set_target(FeedbackType::Speed, 4, -1400.);
            } else {
                motor::set_target(FeedbackType::Speed, 4, 0.);
            }

            // 小陀螺
            let spin = if rc.swl == Switch::L { 1. } else { 0. };

            // 俯仰
            unsafe {
                const MINIMUM: f32 = 3300.;
                const MAXIMUM: f32 = 4500.;

                S += rc.ly * 30. + -rc.my as f32;
                if S < MINIMUM {
                    S = MINIMUM
                } else if S > MAXIMUM {
                    S = MAXIMUM
                }
                motor::set_target(FeedbackType::Angle, 21, S);
            }

            // 底盘
            unsafe {
                let angle = (dm::angle() as f32 - 32768.) / 8192. * PI;
                // rprintln!("{}", angle);

                let x = rc.rx + rc.key.x();
                let y = rc.ry + rc.key.y();

                let mapped_x = (angle.sin() * -y) + (angle.cos() * x);
                let mapped_y = (angle.sin() * x) + (angle.cos() * y);

                static mut LAST: Option<f32> = None;

                let err = -(dm::angle() as f32 - 32768.);
                // rprintln!("{}", dm::angle());

                let r = {
                    if err.abs() < 50. {
                        LAST = None;

                        0.
                    } else {
                        let r = err * 1. + (err - LAST.unwrap_or(err)) * 1.;

                        LAST = Some(err);

                        r
                    }
                };

                let r = if r > 2000. {
                    2000.
                } else if r < -2000. {
                    -2000.
                } else {
                    r
                };

                // let r = 0.;

                cc::set_speed(
                    mapped_x * 5000.,
                    mapped_y * 5000.,
                    r,
                    // (spin + rc.lx + rc.key.z()) * 3000.,
                );

                YAW += (spin + rc.lx) * 0.051;

                // rprintln!("YAW_MANUAL={}", YAW_MANUAL);
                YAW_MANUAL += (rc.scroll * PI / 30.) + (-rc.mx as f32 / 2000.);
                // rprintln!("{}", POS);

                // 一圈大概 16384
            }
        }

        let ch104_result = ch104_recv();
        if let Ok(frame) = ch104_result {
            // rprintln!("{}", frame.yaw);
            unsafe {
                static mut COUNT: isize = 0;
                static mut LAST: Option<f32> = None;

                // static mut POS: f32 = 0.;

                let yaw = frame.yaw;

                if let Some(last) = LAST.take() {
                    if yaw > last + PI {
                        // 突然变得很大
                        COUNT -= 1;
                    } else if yaw + PI < last {
                        // 突然变得很小
                        COUNT += 1;
                    };

                    // if (yaw - last).abs() > PI / 100. {
                    //     buzzer.enable(Channel::C3);
                    // } else {
                    //     buzzer.disable(Channel::C3)
                    // }

                    // dm::set_speed(-(yaw - last) * 100.);
                }

                LAST = Some(yaw);

                let infinite_rad = COUNT as f32 * 2. * PI + yaw - ch104_init;

                // rprintln!("{}", rad);
                // rprintln!("{}", err);
                // rprintln!("{}", POS);

                // rprintln!("{}", target_yaw);
                // rprintln!("{} {}", infinite_rad, ch104_init);

                let err = (infinite_rad) - (target_yaw);
                // POS += err * 0.01;

                // rprintln!(
                //     "ir={} count={} rad={} im={} is={} tg={}",
                //     infinite_rad,
                //     COUNT,
                //     yaw,
                //     dm_init,
                //     ch104_init,
                //     POS
                // );

                // if RCFRAME.swl == Switch::H {
                //     dm::set_pos(0., PI);
                // } else {
                //     dm::set_pos(POS + YAW + YAW_MANUAL, PI * 2.);
                // }

                // dm::set_pos(-infinite_rad, 2. * PI);

                // dm::set_pos(POS);

                dm_speed += -err * 8.;
                dm::set_speed(dm_speed);
            }
        }

        // if dr16_result.is_ok() {
        // }
    }
}

fn calc_err(target: f32, actual: f32) -> f32 {
    if actual > target + PI {
        // 突然变得很大
        actual - (target + 2. * PI)
    } else if actual + PI < target {
        // 突然变得很小
        (actual + 2. * PI) - target
    } else {
        actual - target
    }
}

// CH104
#[interrupt]
fn USART1() {
    free(|cs| {
        let mut rx_transfer = U1_RX_TRANSFER.borrow(cs).borrow_mut();
        let rx_transfer = rx_transfer.as_mut().unwrap();

        rx_transfer.pause(|_| {});
        _ = rx_transfer.next_transfer(unsafe { CH104_FRAME.assume_init_mut() });

        rx_transfer.clear_idle_interrupt();
    })
}

// DR16
#[interrupt]
fn USART3() {
    free(|cs| {
        let mut rx_transfer = U3_RX_TRANSFER.borrow(cs).borrow_mut();
        let rx_transfer = rx_transfer.as_mut().unwrap();

        rx_transfer.pause(|_| {});
        _ = rx_transfer.next_transfer(unsafe { DR16_FRAME.assume_init_mut() });

        rx_transfer.clear_idle_interrupt();
    })
}

// 裁判系统
#[interrupt]
fn USART6() {
    free(|cs| {
        let mut u6 = U6.borrow(cs).borrow_mut();
        let u6 = u6.as_mut().unwrap();
        if u6.is_rx_not_empty() {
            // 数据就绪
            referee::handle_single_byte_data(u6.read().unwrap());
        }
        if u6.is_idle() {
            // 重置状态机
            referee::reset_rx_state();
        }
    })
}

#[interrupt]
fn DMA1_STREAM1() {
    free(|cs| {
        let mut rx_transfer = U3_RX_TRANSFER.borrow(cs).borrow_mut();
        let rx_transfer = rx_transfer.as_mut().unwrap();
        if rx_transfer.is_transfer_complete() {
            DR16_FRAME_RECEIVED.store(true, Ordering::Relaxed);
        }
        rx_transfer.clear_flags(DmaFlag::TransferComplete);
    });
}

#[interrupt]
fn DMA2_STREAM5() {
    free(|cs| {
        let mut rx_transfer = U1_RX_TRANSFER.borrow(cs).borrow_mut();
        let rx_transfer = rx_transfer.as_mut().unwrap();
        if rx_transfer.is_transfer_complete() {
            CH104_FRAME_RECEIVED.store(true, Ordering::Relaxed);
        }
        rx_transfer.clear_flags(DmaFlag::TransferComplete);
    });
}
