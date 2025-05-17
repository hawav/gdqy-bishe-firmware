use core::{
    cell::RefCell,
    sync::atomic::{AtomicBool, Ordering},
};

use cortex_m::interrupt::{free, Mutex};
use stm32f4xx_hal::{
    interrupt,
    pac::{self, USART1},
    prelude::{_embedded_hal_serial_nb_Read, _embedded_hal_serial_nb_Write},
    serial::TxListen,
    uart::{self, RxISR, TxISR},
};

pub struct SerialBuf {
    buf: [u8; 2048],
    head: usize,
    tail: usize,
}

#[derive(Debug)]
pub enum Error {
    Full,
    Empty,
}

impl SerialBuf {
    pub const fn new() -> Self {
        Self {
            buf: [0; 2048],
            head: 0,
            tail: 0,
        }
    }

    pub fn push(&mut self, dat: u8) -> Result<(), Error> {
        if (self.tail + 1) % self.buf.len() == self.head {
            return Err(Error::Full);
        }
        self.buf[self.tail] = dat;
        self.tail = (self.tail + 1) % self.buf.len();
        Ok(())
    }

    pub fn pop_left(&mut self) -> Result<u8, Error> {
        if self.tail == self.head {
            return Err(Error::Empty);
        }
        let dat = self.buf[self.head];
        self.head = (self.head + 1) % self.buf.len();
        Ok(dat)
    }
}

pub static U1_TX: Mutex<RefCell<Option<uart::Tx<USART1>>>> = Mutex::new(RefCell::new(None));
pub static U1_RX: Mutex<RefCell<Option<uart::Rx<USART1>>>> = Mutex::new(RefCell::new(None));
pub static TX: Mutex<RefCell<SerialBuf>> = Mutex::new(RefCell::new(SerialBuf::new()));
pub static RX: Mutex<RefCell<SerialBuf>> = Mutex::new(RefCell::new(SerialBuf::new()));

#[interrupt]
fn USART1() {
    pac::NVIC::unpend(interrupt::USART1);
    free(|cs| {
        // 处理发送
        {
            let mut tx = U1_TX.borrow(cs).borrow_mut();
            let tx = tx.as_mut().unwrap();
            if tx.is_tx_empty() {
                let mut tx_buf = TX.borrow(cs).borrow_mut();
                if let Ok(dat) = tx_buf.pop_left() {
                    tx.write(dat).unwrap();
                } else {
                    tx.unlisten();
                    TX_BUSY.store(false, Ordering::SeqCst);
                }
            }
        };

        // 处理接收
        let dat = {
            let mut rx = U1_RX.borrow(cs).borrow_mut();
            let rx = rx.as_mut().unwrap();
            if rx.is_rx_not_empty() {
                if let Ok(dat) = rx.read() {
                    Some(dat)
                } else {
                    None
                }
            } else {
                None
            }
        };
        if let Some(dat) = dat {
            let mut rx = RX.borrow(cs).borrow_mut();
            rx.push(dat).unwrap();
        }
    })
}

pub fn u1_get() -> Result<u8, Error> {
    free(|cs| {
        let mut rx = RX.borrow(cs).borrow_mut();
        rx.pop_left()
    })
}

static TX_BUSY: AtomicBool = AtomicBool::new(false);

pub fn u1_send(mut dat: &[u8]) {
    free(|cs| {
        {
            let mut tx = U1_TX.borrow(cs).borrow_mut();
            let tx = tx.as_mut().unwrap();
            let is_tx_running = TX_BUSY.swap(true, Ordering::SeqCst);
            if !is_tx_running {
                tx.write(dat[0]).unwrap();
                tx.listen();
                dat = &dat[1..];
            }
        };

        // 存到 Ringbuf
        let mut tx = TX.borrow(cs).borrow_mut();
        for b in dat.into_iter() {
            tx.push(*b).unwrap();
        }
    });
}
