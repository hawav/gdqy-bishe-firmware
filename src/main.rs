#![no_std]
#![no_main]

extern crate alloc;

pub mod c620;
pub mod can;
pub mod cc;
pub mod ch104;
pub mod context;
mod dial_controller;
pub mod gm6020;
mod keyboard;
pub mod motor;
mod pid;
pub mod profile;
mod referee;
pub mod serial;
pub mod super_cap;

use core::{
    cell::RefCell,
    f32::consts::PI,
    fmt::Write,
    mem::MaybeUninit,
    sync::atomic::{AtomicUsize, Ordering},
};

use alloc::{
    boxed::Box,
    format,
    string::{String, ToString},
    vec::Vec,
};
use bxcan::{Frame, StandardId};
use ch104::CH104_FRAME_RECEIVED;
use context::{set_context, Context, DialAlgo};
use cortex_m::interrupt::{free, Mutex};
use cortex_m_rt::entry;
use dial_controller::{
    absolute_continuous, demonstrate, go_to, relative_continuous, relative_discrete, DialAlgorithm,
    DIAL_CONTROLLER,
};
use embedded_hal::watchdog::Watchdog;
use fugit::Duration;
use gm6020::{load_logical_offset, set_logical_offset, ANGLE, LOGICAL_OFFSET};
use hal::{
    can::CanExt,
    dma::{config::DmaConfig, DmaFlag, StreamX, StreamsTuple, Transfer},
    gpio::GpioExt,
    interrupt,
    pac::{self, DMA2, TIM4, USART6},
    prelude::*,
    rcc::RccExt,
    timer::{self, Channel, Channel3, ChannelBuilder, PwmHz},
    uart,
    watchdog::IndependentWatchdog,
};
use keyboard::{KeyboardPins, KBPINS, KBTIMER};
use nb::block;
use num_traits::Signed;
use panic_rtt_target as _;
use profile::{Profile, ACTIVE_PROFILE};
use referee::RxState;
use rtt_target::{rprint, rprintln, rtt_init_print};
use serial::{u1_get, u1_send, U1_RX, U1_TX};
use stm32f4xx_hal::{
    self as hal,
    gpio::{Input, Output, Pin, PinState},
    pac::{TIM2, USART1},
    timer::Counter,
    uart::config::StopBits,
};

use crate::{
    can::{CAN1, CAN2},
    ch104::ch104_recv,
    motor::FeedbackType,
    referee::U6,
};

#[allow(unused_imports)]
use num_traits::float::Float;

static BUZZER: Mutex<RefCell<Option<PwmHz<TIM4, ChannelBuilder<TIM4, 2>>>>> =
    Mutex::new(RefCell::new(None));

pub fn start_buzzer() {
    free(|cs| {
        BUZZER
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .enable(Channel::C3)
    });
}

pub fn stop_buzzer() {
    free(|cs| {
        BUZZER
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .disable(Channel::C3)
    });
}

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

static mut FEED_SPEED: f32 = 3000.;

#[cfg(debug_assertions)]
const SHOOT_SPEED: f32 = 550.;
#[cfg(not(debug_assertions))]
const SHOOT_SPEED: f32 = 7000.;

use embedded_alloc::LlffHeap as Heap;

#[global_allocator]
static HEAP: Heap = Heap::empty();

#[entry]
fn main() -> ! {
    // Initialize the allocator BEFORE you use it
    {
        use core::mem::MaybeUninit;
        const HEAP_SIZE: usize = 1024;
        static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_SIZE] = [MaybeUninit::uninit(); HEAP_SIZE];
        unsafe { HEAP.init(&raw mut HEAP_MEM as usize, HEAP_SIZE) }
    }

    rtt_init_print!();

    let (dp, mut cp) = (
        pac::Peripherals::take().unwrap(),
        cortex_m::peripheral::Peripherals::take().unwrap(),
    );

    // motor::set_target(FeedbackType::Speed, 0, 0.);
    // motor::set_target(FeedbackType::Speed, 1, 0.);
    // motor::set_target(FeedbackType::Speed, 2, 0.);
    // motor::set_target(FeedbackType::Speed, 3, 0.);
    // motor::set_target(FeedbackType::Speed, 4, 0.);
    // motor::set_target(FeedbackType::Speed, 12, 0.);
    // motor::set_target(FeedbackType::Speed, 13, 0.);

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

    let mut pl = pe.pe11.into_push_pull_output_in_state(PinState::Low);
    let mut clk = pe.pe13.into_push_pull_output_in_state(PinState::Low);
    let dat = pe.pe14.into_input();

    let mut keyboard_timer = dp.TIM2.counter_us(&clocks);
    keyboard_timer.start(1.secs()).unwrap();
    keyboard_timer.listen(timer::Event::Update);

    pac::NVIC::unpend(interrupt::TIM2);
    unsafe { pac::NVIC::unmask(interrupt::TIM2) };

    free(|cs| {
        *KBTIMER.borrow(cs).borrow_mut() = Some(keyboard_timer);
        *KBPINS.borrow(cs).borrow_mut() = Some(KeyboardPins { load: pl, clk, dat });
    });

    let dma1 = StreamsTuple::new(dp.DMA1);
    let dma2 = StreamsTuple::new(dp.DMA2);

    let mut buzzer = dp.TIM4.pwm_hz(Channel3::new(pd.pd14), 3.kHz(), &clocks);
    buzzer.set_polarity(timer::Channel::C3, timer::Polarity::ActiveHigh);
    buzzer.set_duty(timer::Channel::C3, buzzer.get_max_duty() / 2);

    free(|cs| *BUZZER.borrow(cs).borrow_mut() = Some(buzzer));

    {
        let mut u1 = dp
            .USART1
            .serial::<u8>(
                (pa.pa9, pb.pb7),
                uart::Config::default()
                    .baudrate(921600.bps())
                    .wordlength_8()
                    .parity_none()
                    // .dma(uart::config::DmaConfig::Tx)
                    .stopbits(uart::config::StopBits::STOP1),
                &clocks,
            )
            .unwrap();

        // loop {
        //     _ = u1.write_str("WeiJun Dial Firmware v0.1.0\n");
        //     // delay.delay_ms(3000);
        // }

        // loop {
        //     // if let Ok(_) = u1.write(b'6') {
        //     //     rprintln!("{}", b'6');
        //     // }
        //     while let Ok(dat) = u1.read() {
        //         rprintln!("{:X} ", dat);
        //         u1.write(dat).unwrap();
        //     }
        // }

        // u1.listen_idle();

        // let mut rx_transfer = Transfer::init_peripheral_to_memory(
        //     dma2.5,
        //     u1,
        //     unsafe { CH104_FRAME.assume_init_mut() },
        //     None,
        //     DmaConfig::default()
        //         .memory_increment(true)
        //         .fifo_enable(true)
        //         .transfer_complete_interrupt(true),
        // );

        // rx_transfer.start(|_| {});

        let (mut u1_tx, mut u1_rx) = u1.split();

        // loop {
        //     if let Ok(dat) = u1_rx.read() {
        //         rprint!("{}", dat as char);
        //     }
        // }

        u1_rx.listen();

        free(|cs| {
            *U1_TX.borrow(cs).borrow_mut() = Some(u1_tx);
            *U1_RX.borrow(cs).borrow_mut() = Some(u1_rx);
        });

        // rprintln!("准备开中断");
        // pac::NVIC::unpend(interrupt::USART1);
        // unsafe { pac::NVIC::unmask(interrupt::USART1) };

        // loop {}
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

        // loop {
        //     let force = 300i16;
        //     let frame = Frame::new_data(
        //         StandardId::new(0x1fe).unwrap(),
        //         [(force >> 8) as u8, force as u8],
        //     );
        //     _ = can.transmit(&frame);
        // }

        can.enable_interrupt(bxcan::Interrupt::Fifo0MessagePending);

        free(|cs| {
            *CAN1.borrow(cs).borrow_mut() = Some(can);
        });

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
    };

    rprintln!("准备开中断");

    DIAL_CONTROLLER.set_dial_algo(Box::new(
        absolute_continuous::AbsoluteContinuousDialAlgo::new(), // 绝对连续
                                                                // relative_discrete::RelativeDiscreteDialAlgo::new(), // 相对离散
                                                                // relative_continuous::RelativeContinuousDialAlgo::new(),
    ));

    // 开中断
    pac::NVIC::unpend(interrupt::CAN1_RX0);
    unsafe { pac::NVIC::unmask(interrupt::CAN1_RX0) };
    unsafe {
        cp.NVIC.set_priority(interrupt::CAN1_RX0, 16);
    };

    pac::NVIC::unpend(interrupt::CAN2_RX0);
    unsafe { pac::NVIC::unmask(interrupt::CAN2_RX0) };

    pac::NVIC::unpend(interrupt::DMA1_STREAM1);
    unsafe { pac::NVIC::unmask(interrupt::DMA1_STREAM1) };

    pac::NVIC::unpend(interrupt::USART3);
    unsafe { pac::NVIC::unmask(interrupt::USART3) };

    pac::NVIC::unpend(interrupt::DMA2_STREAM5);
    unsafe { pac::NVIC::unmask(interrupt::DMA2_STREAM5) };

    pac::NVIC::unpend(interrupt::USART6);
    unsafe { pac::NVIC::unmask(interrupt::USART6) };

    pac::NVIC::unpend(interrupt::USART1);
    unsafe { pac::NVIC::unmask(interrupt::USART1) };

    // delay.delay_ms(1500);

    rprintln!("中断已开");

    // // 陀螺仪初始转向弧度
    // rprintln!("等待陀螺仪数据");
    // let ch104_init = ch104::wait_for_init();
    // // let ch104_init = 0.;
    // rprintln!("ch104 init {}", ch104_init);

    // static mut S: f32 = 0.;
    // rprintln!("等待俯仰电机数据");
    // unsafe { S = motor::wait_for_init(21) };
    // // dm::set_speed(0.);

    // // buzzer.enable(Channel::C3);

    // super_cap::set_power_limit(45);
    // let mut target_yaw = 0.;

    // let mut iwdg = IndependentWatchdog::new(dp.IWDG);
    // iwdg.start(1000.millis());

    rprintln!("进入循环");

    let mut line = String::new();
    loop {
        // motor::set_target(FeedbackType::Speed, 8, 0.);
        if let Ok(dat) = u1_get() {
            let ch = dat as char;
            if ch == '\n' {
                rprintln!("{}", line);
                handle_line(&line);
                line.clear();
            } else {
                line.push(ch);
            }
        }
    }

    let mut deviation = 0;

    // loop {
    //     // unsafe {
    //     //     cc::set_speed(
    //     //         (referee::RC.mx as f32) / 200. * super_cap::BOOST_FACTOR,
    //     //         (referee::RC.my as f32) / 200. * super_cap::BOOST_FACTOR,
    //     //         (referee::RC.mscroll as f32) / 20. * super_cap::BOOST_FACTOR,
    //     //         // (spin + rc.lx + rc.key.z()) * 3000.,
    //     //     );
    //     // }

    //     let dr16_result = dr16_recv();
    //     if let Ok(rc) = dr16_result.as_ref() {
    //         // iwdg.feed();
    //         // rprintln!("{:?}", rc);

    //         // dm::set_speed(rc.lx * 4.);
    //         // if rc.lx.abs() > 0.05 {
    //         //     start_buzzer();
    //         // } else {
    //         //     stop_buzzer();
    //         // }

    //         // 摩擦轮
    //         if rc.swr == Switch::L || rc.ml != 0 || rc.mr != 0 {
    //             motor::set_target(FeedbackType::Speed, 12, SHOOT_SPEED);
    //             motor::set_target(FeedbackType::Speed, 13, -SHOOT_SPEED);
    //         } else {
    //             motor::set_target(FeedbackType::Speed, 12, 0.);
    //             motor::set_target(FeedbackType::Speed, 13, 0.);
    //         }

    //         // 供弹
    //         if rc.swr == Switch::L || rc.ml != 0 {
    //             motor::set_target(FeedbackType::Speed, 4, -unsafe { FEED_SPEED });
    //         } else {
    //             motor::set_target(FeedbackType::Speed, 4, 0.);
    //         }

    //         // 俯仰
    //         unsafe {
    //             const MINIMUM: f32 = 3300.;
    //             const MAXIMUM: f32 = 4500.;

    //             S += rc.ly * 30. + -rc.my as f32;
    //             if S < MINIMUM {
    //                 S = MINIMUM
    //             } else if S > MAXIMUM {
    //                 S = MAXIMUM
    //             }
    //             motor::set_target(FeedbackType::Angle, 21, S);
    //         }

    //         unsafe { RCFRAME = rc.clone() };
    //     }

    //     let ch104_result = ch104_recv();
    //     if let Ok(frame) = ch104_result {
    //         // rprintln!("{}", frame.yaw);
    //         unsafe {
    //             static mut COUNT: isize = 0;
    //             static mut LAST: Option<f32> = None;

    //             // static mut POS: f32 = 0.;

    //             let yaw = frame.yaw;

    //             if let Some(last) = LAST.take() {
    //                 if yaw > last + PI {
    //                     // 突然变得很大
    //                     COUNT -= 1;
    //                 } else if yaw + PI < last {
    //                     // 突然变得很小
    //                     COUNT += 1;
    //                 };

    //                 // if (yaw - last).abs() > PI / 100. {
    //                 //     buzzer.enable(Channel::C3);
    //                 // } else {
    //                 //     buzzer.disable(Channel::C3)
    //                 // }
    //             }

    //             LAST = Some(yaw);

    //             let infinite_rad = COUNT as f32 * 2. * PI + yaw - ch104_init;

    //             // rprintln!("{}", rad);
    //             // rprintln!("{}", err);
    //             // rprintln!("{}", POS);

    //             // rprintln!("{}", target_yaw);
    //             // rprintln!("{} {}", infinite_rad, ch104_init);

    //             let target_yaw = if RCFRAME.key.ctrl() {
    //                 target_yaw + PI
    //             } else {
    //                 target_yaw
    //             };

    //             let err = (infinite_rad) - (target_yaw);

    //             let dm_speed = -err * 10.;

    //             {
    //                 // static mut LAST: f32 = 0.;

    //                 // LAST = err;
    //             }

    //             // #[cfg(not(debug_assertions))]
    //         }
    //     }

    // if dr16_result.is_ok() {
    // }
    // }
}

fn handle_line(line: &str) {
    if line.ends_with("!") {
        match line {
            "home!" => {
                rprintln!("回家");
                go_to(0.);
            }
            "demo!" => {
                rprintln!("演示");
                demonstrate();
            }
            _ => {
                rprintln!("未知指令 {}", line);
            }
        }
        return;
    }
    let mut line = line.split('=');
    let Some(key) = line.next() else {
        rprintln!("无效的指令");
        return;
    };
    let Some(value) = line.next() else {
        rprintln!("无效的指令");
        return;
    };
    match key {
        "p" => {
            // 设置 profile
            let mut parts = value.split(':');
            let Some(left) = parts.next() else {
                rprintln!("错误的参数");
                return;
            };
            let Some(right) = parts.next() else {
                rprintln!("错误的参数");
                return;
            };
            let Ok(left) = left.parse() else {
                rprintln!("错误的参数");
                return;
            };
            let Ok(right) = right.parse() else {
                rprintln!("错误的参数");
                return;
            };
            if left >= right {
                rprintln!("错误的范围");
                return;
            }
            ACTIVE_PROFILE.set(Profile { left, right });
        }
        "r" => {
            // 设置范围
            // let mut parts = value.split(':');
            // let Some(min) = parts.next() else {
            //     rprintln!("错误的参数");
            //     return;
            // };
            // let Some(cur) = parts.next() else {
            //     rprintln!("错误的参数");
            //     return;
            // };
            // let Some(max) = parts.next() else {
            //     rprintln!("错误的参数");
            //     return;
            // };
            // let Ok(min) = min.parse() else {
            //     rprintln!("错误的参数");
            //     return;
            // };
            // let Ok(cur) = cur.parse::<i32>() else {
            //     rprintln!("错误的参数");
            //     return;
            // };
            // let Ok(max) = max.parse() else {
            //     rprintln!("错误的参数");
            //     return;
            // };

            rprintln!("暂不支持");
            // free(|cs| {
            //     let angle = {
            //         let angle = unsafe { ANGLE.round() } as i32;
            //         let max = MAX.load(Ordering::SeqCst);
            //         let min = MIN.load(Ordering::SeqCst);
            //         if angle > max {
            //             max
            //         } else if angle < min {
            //             min
            //         } else {
            //             angle
            //         }
            //     };
            //     MIN.store(min, Ordering::SeqCst);
            //     MAX.store(max, Ordering::SeqCst);
            //     set_logical_offset(load_logical_offset() + (cur - angle) as f32);
            // });
        }
        "a" => match value {
            "ac" => {
                DIAL_CONTROLLER.set_dial_algo(Box::new(
                    absolute_continuous::AbsoluteContinuousDialAlgo::new(), // 绝对连续
                ));
            }
            "rc" => {
                DIAL_CONTROLLER.set_dial_algo(Box::new(
                    relative_continuous::RelativeContinuousDialAlgo::new(), // 相对连续
                ));
            }
            "rd" => {
                DIAL_CONTROLLER.set_dial_algo(Box::new(
                    relative_discrete::RelativeDiscreteDialAlgo::new(), // 相对连续
                ));
            }
            _ => rprintln!("不知道 {} 是什么", value),
        },
        "c" => {
            // c=ctx1name:rc:0:0:1,ctx2name:rd:0:0:1
            let mut ctx_parts = value.split(',');
            for (i, ctx_part) in ctx_parts.enumerate() {
                if i > 1 {
                    break;
                }

                // "" 代表不改变
                if ctx_part != "" {
                    let parts: Vec<_> = ctx_part.split(':').collect();
                    if parts.len() != 6 {
                        rprintln!("无效的环境配置")
                    } else {
                        let (Ok(min), Ok(now), Ok(max), Ok(algo), Ok(magnitude)) = (
                            parts[1].parse(),
                            parts[2].parse(),
                            parts[3].parse(),
                            DialAlgo::try_from(parts[4]),
                            parts[5].parse(),
                        ) else {
                            return;
                        };

                        let ctx = Context {
                            name: parts[0].to_string(),
                            value: (min, now, max),
                            algo,
                            magnitude,
                        };

                        rprintln!("{} {:?}", i, ctx);

                        set_context(i, ctx);
                    }
                }
            }
        }
        // "l" => {
        //     // 设置最小值
        //     let Ok(min) = value.parse() else {
        //         rprintln!("错误的最小值");
        //         return;
        //     };

        //     gm6020::MIN.store(min, Ordering::SeqCst);
        // }
        // "r" => {
        //     // 设置最大值
        //     let Ok(max) = value.parse() else {
        //         rprintln!("错误的最大值");
        //         return;
        //     };

        //     gm6020::MAX.store(max, Ordering::SeqCst);
        // }
        // "c" => {
        //     static mut Z: i32 = 0;
        //     unsafe {
        //         // 设置最大值
        //         let Ok(cur) = value.parse::<i32>() else {
        //             rprintln!("错误的当前值");
        //             return;
        //         };

        //         // Z += cur;

        //         let mut angle = ANGLE.round() as i32;
        //         let max = MAX.load(Ordering::SeqCst);
        //         let min = MIN.load(Ordering::SeqCst);
        //         if angle > max {
        //             angle = max;
        //         } else if angle < min {
        //             angle = min;
        //         }
        //         gm6020::ZERO.fetch_add(cur - angle, Ordering::SeqCst);
        //     }
        // }
        _ => {
            rprintln!("不知道怎么改变 {} 的值", key);
        }
    }
}

// CH104
static mut DATA: String = String::new();

// #[interrupt]
// fn USART1() {
//     pac::NVIC::unpend(interrupt::USART1);
//     free(|cs| {
//         let mut rx = U1_RX_TRANSFER.borrow(cs).borrow_mut();
//         let rx = rx.as_mut().unwrap();
//         if rx.is_rx_not_empty() {
//             loop {
//                 match rx.read() {
//                     Ok(dat) => {
//                         unsafe {
//                             if dat != b'\n' {
//                                 DATA.push(dat as char);
//                             } else {
//                                 rprintln!("{}", DATA);
//                                 DATA = String::new();
//                             }
//                         }

//                         // rprint!("{}", dat as char);
//                     }
//                     Err(nb::Error::WouldBlock) => {
//                         break;
//                     }
//                     // _ => {}
//                     Err(e) => {
//                         rprintln!("{:?}", e);
//                     }
//                 }
//             }
//         }
//     })
// }

// #[interrupt]
// fn DMA2_STREAM5() {
//     free(|cs| {
//         let mut rx_transfer = U1_TX_TRANSFER.borrow(cs).borrow_mut();
//         let rx_transfer = rx_transfer.as_mut().unwrap();
//         if rx_transfer.is_transfer_complete() {
//             CH104_FRAME_RECEIVED.store(true, Ordering::Relaxed);
//         }
//         rx_transfer.clear_flags(DmaFlag::TransferComplete);
//     });
// }

pub static HALT_R: AtomicUsize = AtomicUsize::new(0);

pub fn halt_r_for_some_time() {
    HALT_R.store(100, Ordering::Relaxed);
}

fn str_to_dial_algo(algo: &str) -> Result<Box<dyn DialAlgorithm>, ()> {
    Ok(match algo {
        "ac" => {
            Box::new(
                absolute_continuous::AbsoluteContinuousDialAlgo::new(), // 绝对连续
            )
        }
        "rc" => {
            Box::new(
                relative_continuous::RelativeContinuousDialAlgo::new(), // 相对连续
            )
        }
        "rd" => {
            Box::new(
                relative_discrete::RelativeDiscreteDialAlgo::new(), // 相对连续
            )
        }
        _ => {
            rprintln!("不知道 {} 是什么", algo);
            return Err(());
        }
    })
}
