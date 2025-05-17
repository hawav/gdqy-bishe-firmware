use core::{
    cell::RefCell,
    sync::atomic::{AtomicBool, AtomicI32, AtomicU16, AtomicUsize, Ordering},
};

use alloc::{boxed::Box, format};
use cortex_m::interrupt::{free, Mutex};
use fugit::{Duration, ExtU32};
use rtt_target::rprintln;
use stm32f4xx_hal::{
    gpio::{Input, Output, Pin},
    interrupt,
    pac::TIM2,
    timer::Counter,
    ClearFlags,
};
use weijun_dial::MR;

use crate::{
    context::notify,
    dial_controller::{relative_continuous, relative_discrete, DIAL_CONTROLLER},
    gm6020::{load_actual_position, load_logical_offset, PHYSICAL_POSITION},
    serial::u1_send,
};

pub struct KeyboardPins {
    pub load: Pin<'E', 11, Output>,
    pub clk: Pin<'E', 13, Output>,
    pub dat: Pin<'E', 14, Input>,
}

pub static KBPINS: Mutex<RefCell<Option<KeyboardPins>>> = Mutex::new(RefCell::new(None));
pub static KBTIMER: Mutex<RefCell<Option<Counter<TIM2, 1000000>>>> = Mutex::new(RefCell::new(None));

#[interrupt]
fn TIM2() {
    free(|cs| {
        let mut timer = KBTIMER.borrow(cs).borrow_mut();
        let timer = timer.as_mut().unwrap();
        timer.cancel().unwrap();
        timer.clear_all_flags();
    });

    let time = unsafe {
        static mut STATE: KBScannerState = KBScannerState::Sleeping;
        static mut k: u16 = 0;

        free(|cs| {
            let mut pins = KBPINS.borrow(cs).borrow_mut();
            let pins = pins.as_mut().unwrap();

            STATE = match STATE {
                KBScannerState::Sleeping => {
                    // 锁寄存器

                    pins.load.set_high();

                    KBScannerState::Reading(0)
                }
                KBScannerState::Reading(i) => {
                    pins.clk.set_low();
                    let clicked = pins.dat.is_low();
                    if clicked {
                        k |= 1 << i;
                    }

                    if i < 8 {
                        KBScannerState::Clocking(i + 1)
                    } else {
                        // Done
                        handle_key_updated(ActualKeyCode(k));
                        k = 0;
                        pins.load.set_low();
                        KBScannerState::Sleeping
                    }
                }
                KBScannerState::Clocking(i) => {
                    pins.clk.set_high();
                    KBScannerState::Reading(i)
                }
            };
        });

        // 计算延时时间
        let hold_time: Duration<u32, 1, 1000000> = 100.micros();

        match STATE {
            KBScannerState::Sleeping => 1.millis(),
            KBScannerState::Clocking(_) | KBScannerState::Reading(_) => hold_time,
        }
    };

    free(|cs| {
        KBTIMER
            .borrow(cs)
            .borrow_mut()
            .as_mut()
            .unwrap()
            .start(time)
            .unwrap();
    });
}

pub enum KBScannerState {
    Sleeping,
    Clocking(usize),
    Reading(usize),
}

pub struct ActualKeyCode(u16);

impl ActualKeyCode {
    fn to_logical(&self) -> LogiaclKeyCode {
        let k = self.0;
        LogiaclKeyCode((k & 0xf) | ((k & 0xf0) << 1) | ((k & 0x100) >> 4))
    }
}

#[derive(Clone)]
pub struct LogiaclKeyCode(u16);

impl LogiaclKeyCode {
    pub fn has_thumb_key_pressed(&self) {}
}

static KEY_PRESSED: MR<[u8; 9]> = MR::new([0u8; 9]);

pub static THUMB_KEY_PRESSED: AtomicBool = AtomicBool::new(false);

fn handle_key_updated(k: ActualKeyCode) {
    let k = k.to_logical();

    unsafe {
        static mut CD: usize = 10;
        CD -= 1;
        if CD == 0 {
            u1_send(format!("k:{}\n", k.0).as_bytes()); // 同步
            CD = 10;
        }
    }

    // static LAST_KEY: AtomicU16 = AtomicU16::new(0);
    // let lk = LAST_KEY.swap(k.0, Ordering::SeqCst);
    // let key_changed = lk != k.0;

    static THUMB: AtomicI32 = AtomicI32::new(-1);

    // 按键状态改变
    let mut lk = KEY.get().0;
    let mut key_pressed = KEY_PRESSED.get();
    for i in 0..9 {
        let key = i as i32;
        if k.0 & (1 << i) != 0 {
            // 按键按下
            if key_pressed[i] < MAX {
                key_pressed[i] += 1;
                if key_pressed[i] == MAX {
                    let has_pressed = lk & (1 << i) != 0;
                    if !has_pressed {
                        lk |= 1 << i;
                        // 按键按下
                        if let Err(thumb) =
                            THUMB.compare_exchange(-1, key, Ordering::SeqCst, Ordering::SeqCst)
                        {
                            // 相对按键
                            let relative_key = (key - thumb + 9) % 9;

                            match relative_key {
                                6 => {
                                    notify("dindex");
                                    rprintln!("食指按下")
                                }
                                5 => {
                                    notify("dmiddle");
                                    rprintln!("中指按下")
                                }
                                _ => {}
                            }

                            // rprintln!(
                            //     "按键 {} ({}-{}) 在 {}° 按下",
                            //     relative_key,
                            //     key,
                            //     thumb,
                            //     key_pos
                            // );
                        } else {
                            rprintln!("大拇指按键按下");
                        }

                        // DIAL_CONTROLLER.set_dial_algo(Box::new(
                        //     relative_continuous::RelativeContinuousDialAlgo::new(), // 相对连续
                        // ));
                    }
                }
            }
        } else {
            // 按键松开
            if key_pressed[i] > 0 {
                key_pressed[i] -= 1;
                if key_pressed[i] == 0 {
                    let has_pressed = lk & (1 << i) != 0;
                    if has_pressed {
                        lk &= !(1 << i);
                        if let Err(thumb) =
                            THUMB.compare_exchange(key, -1, Ordering::SeqCst, Ordering::SeqCst)
                        {
                            // 相对按键
                            let relative_key = (key - thumb + 9) % 9;

                            match relative_key {
                                6 => {
                                    notify("uindex");
                                    rprintln!("食指松开")
                                }
                                5 => {
                                    notify("umiddle");
                                    rprintln!("中指松开")
                                }
                                _ => {}
                            }
                        } else {
                            // todo：大拇指松开，那么所有按键都认为松开
                        }
                    }
                    // rprintln!("按键 {} 松开", key);
                }
            }
        }
    }

    KEY_PRESSED.set(key_pressed);
    KEY.set(LogiaclKeyCode(lk));

    // if key_changed {
    //     // 检查哪些按键更新了
    //     let modified_keys = k.0 ^ lk;
    //     for i in 0..9 {
    //         if modified_keys & (1 << i) != 0 {
    //             let pos = (PHYSICAL_POSITION.get() + i as f32 / 9.) % 1.;
    //             let key_pos = pos * 360.;

    //             if key_pos >= 110. && key_pos <= 270. {
    //                 let is_thumb_key_down = k.0 & (1 << i) != 0;
    //                 if is_thumb_key_down && key_pressed[i] == MAX {
    //                 } else {
    //                     rprintln!("大拇指松开");
    //                     DIAL_CONTROLLER.set_dial_algo(Box::new(
    //                         relative_discrete::RelativeDiscreteDialAlgo::new(), // 相对连续
    //                     ));
    //                 }
    //             } else {
    //                 rprintln!("按键 {} 在 {}° 发生状态改变", i, key_pos);
    //             }
    //         }
    //     }

    //     KEY.set(k);
    // }
}

const MAX: u8 = 20;
static KEY: MR<LogiaclKeyCode> = MR::new(LogiaclKeyCode(0));
