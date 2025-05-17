use weijun_dial::MR;

#[derive(Clone)]
pub struct Profile {
    pub left: f32,
    pub right: f32,
}

// 确保按键板线不会缠绕的默认 Profile
const PROTECTIVE_PROFILE: Profile = Profile {
    left: -0.3,
    right: 0.2,
};

pub static ACTIVE_PROFILE: MR<Profile> = MR::new(PROTECTIVE_PROFILE);
