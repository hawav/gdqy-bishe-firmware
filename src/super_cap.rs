use rtt_target::rprintln;

pub fn set_power_limit(power_limit: usize) {
    unsafe {
        static mut APPLIED_POWER_LIMIT: Option<usize> = None;
        if APPLIED_POWER_LIMIT == Some(power_limit) {
            return;
        }

        rprintln!("功率设为 {}", power_limit);

        APPLIED_POWER_LIMIT = Some(power_limit);
    }
}
