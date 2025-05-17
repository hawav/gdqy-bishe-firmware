#![no_std]

use core::cell::RefCell;

use cortex_m::interrupt::{free, Mutex};

pub struct MR<T>(pub Mutex<RefCell<T>>);
impl<T> MR<T> {
    pub const fn new(initial: T) -> Self {
        Self(Mutex::new(RefCell::new(initial)))
    }
}

impl<T: Clone> MR<T> {
    pub fn get(&self) -> T {
        free(|cs| self.0.borrow(cs).borrow().clone())
    }

    pub fn set(&self, v: T) {
        free(|cs| *self.0.borrow(cs).borrow_mut() = v);
    }
}
