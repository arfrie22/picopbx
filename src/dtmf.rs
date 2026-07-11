use micromath::F32Ext;

use crate::SAMPLE_RATE;

pub type IIRConsts = (f32, f32, f32, f32, f32);

pub const WINDOW_SIZE: u32 = 620;
// const SAMPLE_FREQ: f64 = 48000.0;
const SAMPLE_FREQ: f64 = SAMPLE_RATE as f64;

pub const HOLD_WINDOWS: u32 = 4;
pub const RELEASE_WINDOWS: u32 = 2;
pub const REJECTION_RATIO: f32 = 3.0;
pub const LOW_THRESHOLD: f32 = 0.25;
pub const HIGH_THRESHOLD: f32 = 0.20;

pub const fn const_sqrt(x: f64) -> f64 {
    if x == 0.0 {
        return 0.0;
    }
    let mut guess = x;
    let mut i = 0;
    while i < 100 {
        guess = 0.5 * (guess + x / guess);
        i += 1;
    }
    guess
}

pub const fn const_cos(x: f64) -> f64 {
    assert!(x < core::f64::consts::PI);
    assert!(x > -core::f64::consts::PI);
    let mut guess = 1.0;
    let mut i = 0;
    let mut last_x = guess;
    while i < 100 {
        i += 1;
        last_x *= -x * x / (((2 * i) as f64) * (((2 * i) - 1) as f64));
        guess += last_x;
    }
    guess
}

pub const fn const_sin(x: f64) -> f64 {
    assert!(x <= core::f64::consts::TAU);
    assert!(x >= -core::f64::consts::TAU);

    let x = {
        if x > core::f64::consts::PI {
            x - core::f64::consts::TAU
        } else if x < -core::f64::consts::PI {
            x + core::f64::consts::TAU
        } else {
            x
        }
    };

    let mut guess = x;
    let mut i = 0;
    let mut last_x = guess;
    while i < 100 {
        i += 1;
        last_x *= -x * x / (((2 * i) as f64) * (((2 * i) + 1) as f64));
        guess += last_x;
    }
    guess
}

pub const fn create_iir_bandpass(low_freq: f64, high_freq: f64, sample_freq: f64) -> IIRConsts {
    assert!(low_freq < high_freq);
    assert!((2.0 * high_freq) < sample_freq);
    let f0 = const_sqrt(low_freq * high_freq);
    let q = f0 / (high_freq - low_freq);
    let omega = core::f64::consts::TAU * f0 / sample_freq;
    let alpha = const_sin(omega) / (2.0 * q);
    let norm = 1.0 + alpha;
    let b = (alpha / norm) as f32;
    let a1 = (-2.0 * const_cos(omega) / norm) as f32;
    let a2 = ((1.0 - alpha) / norm) as f32;
    (b, 0.0, -b, a1, a2)
}

pub struct IIRFilter {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    s1: f32,
    s2: f32,
}

impl IIRFilter {
    pub fn new(consts: IIRConsts) -> Self {
        Self {
            b0: consts.0,
            b1: consts.1,
            b2: consts.2,
            a1: consts.3,
            a2: consts.4,
            s1: 0.0,
            s2: 0.0,
        }
    }
    pub fn reset(&mut self) {
        self.s1 = 0.0;
        self.s2 = 0.0;
    }

    #[inline(always)]
    pub fn next(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.s1;
        self.s1 = self.b1 * x - self.a1 * y + self.s2;
        self.s2 = self.b2 * x - self.a2 * y;
        y
    }
}

pub const DTMF_IIR_CONST: IIRConsts = create_iir_bandpass(300.0, 2000.0, SAMPLE_FREQ);

pub struct FilterWindow<const K: u32> {
    a: f32,
    cos_k: f32, // cos(2 pi n / N)
    sin_k: f32, // sin(2 pi n / N)
    n: u32,
    // cos(step)
    cos_step: f32,
    // sin(step)
    sin_step: f32,
}

impl<const K: u32> FilterWindow<K> {
    const STEP: f32 = core::f32::consts::TAU / (K as f32);
    pub fn new(a: f32) -> Self {
        let cos_step = Self::STEP.cos();
        let sin_step = Self::STEP.sin();
        Self {
            a,
            cos_k: 1.0,
            sin_k: 0.0,
            n: 0,
            cos_step,
            sin_step,
        }
    }
    pub fn reset(&mut self) {
        self.cos_k = 1.0;
        self.sin_k = 0.0;
        self.n = 0;
    }
    #[inline(always)]
    pub fn next(&mut self, x: f32) -> f32 {
        let w = self.a - (1.0 - self.a) * self.cos_k;
        let output = w * x;

        let new_cos = self.cos_k * self.cos_step - self.sin_k * self.sin_step;
        let new_sin = self.sin_k * self.cos_step + self.cos_k * self.sin_step;
        self.cos_k = new_cos;
        self.sin_k = new_sin;

        if self.n == K - 1 {
            self.n = 0;
            self.cos_k = 1.0;
            self.sin_k = 0.0;
        } else {
            self.n += 1;
        }

        output
    }
}

pub type GoertzelCoeffs = (f32, f32, f32);

pub const fn goertzel_coeff(target_freq: f64, sample_freq: f64, n: u32) -> GoertzelCoeffs {
    let k = core::f64::math::round((n as f64 * target_freq) / sample_freq);
    let omega_1 = (core::f64::consts::TAU * (k - 1.0)) / (n as f64);
    let omega_2 = (core::f64::consts::TAU * k) / (n as f64);
    let omega_3 = (core::f64::consts::TAU * (k + 1.0)) / (n as f64);
    (
        (2.0 * const_cos(omega_1)) as f32,
        (2.0 * const_cos(omega_2)) as f32,
        (2.0 * const_cos(omega_3)) as f32,
    )
}

pub struct Goertzel<const K: u32> {
    // iter: [(f32, (f32, f32)); 3],
    coeff: f32,
    s1: f32,
    s2: f32,
    n: u32,
    power: f32,
}

impl<const K: u32> Goertzel<K> {
    pub fn new(coeffs: GoertzelCoeffs) -> Self {
        Self {
            // iter: [
            //     (coeffs.0, (0.0, 0.0)),
            //     (coeffs.1, (0.0, 0.0)),
            //     (coeffs.2, (0.0, 0.0)),
            // ],
            coeff: coeffs.1,
            s1: 0.0,
            s2: 0.0,
            n: 0,
            power: 0.0,
        }
    }

    pub fn reset(&mut self) {
        // self.iter[0].1 = (0.0, 0.0);
        // self.iter[1].1 = (0.0, 0.0);
        // self.iter[2].1 = (0.0, 0.0);
        self.s1 = 0.0;
        self.s2 = 0.0;
        self.n = 0;
        self.power = 0.0;
    }

    // #[inline(always)]
    // fn update_i(&mut self, i: usize, x: f32) {
    //     let s = x + self.iter[i].0 * self.iter[i].1.0 - self.iter[i].1.1;
    //     self.iter[i].1.1 = self.iter[i].1.0;
    //     self.iter[i].1.0 = s;
    // }

    // #[inline(always)]
    // fn calculate_power(&self, i: usize) -> f32 {
    //     if self.normalization < 1e-20 {
    //         return 0.0;
    //     }
    //     let (coeff, (s1, s2)) = self.iter[i];
    //     let power = (s2 * s2 + s1 * s1 - coeff * s1 * s2) / self.normalization;
    //     if power.is_finite() && power > 0.0 {
    //         power
    //     } else {
    //         0.0
    //     }
    // }

    // #[inline(always)]
    // pub fn next(&mut self, x: f32) -> f32 {
    //     self.normalization += x * x;
    //     // self.update_i(0, x);
    //     self.update_i(1, x);
    //     // self.update_i(2, x);

    //     if self.n == K - 1 {
    //         // let p0 = self.calculate_power(0);
    //         let p1 = self.calculate_power(1);
    //         // let p2 = self.calculate_power(2);

    //         // let denom = p0 - 2.0 * p1 + p2;
    //         // self.power = if denom.abs() < 1e-20 {
    //         //     // Flat across the three bins — just use the centre bin.
    //         //     p1
    //         // } else {
    //         //     let delta = (p0 - p2) / (2.0 * denom);
    //         //     // Clamp delta to [-1, 1] so interpolation never escapes the bin.
    //         //     let delta = delta.clamp(-1.0, 1.0);
    //         //     (p1 - 0.25 * (p0 - p2) * delta).max(0.0)
    //         // };

    //         self.power = p1;
    //         self.n = 0;
    //         self.iter[0].1 = (0.0, 0.0);
    //         self.iter[1].1 = (0.0, 0.0);
    //         self.iter[2].1 = (0.0, 0.0);
    //         self.normalization = 0.0;
    //     } else {
    //         self.n += 1;
    //     }

    //     self.power
    // }

    #[inline(always)]
    pub fn next(&mut self, x: f32, norm: f32) -> f32 {
        let s = x + self.coeff * self.s1 - self.s2;
        self.s2 = self.s1;
        self.s1 = s;

        if self.n == K - 1 {
            self.power = if norm < 1e-20 {
                0.0
            } else {
                let p =
                    (self.s2 * self.s2 + self.s1 * self.s1 - self.coeff * self.s1 * self.s2) / norm;
                if p.is_finite() && p > 0.0 { p } else { 0.0 }
            };
            self.n = 0;
            self.s1 = 0.0;
            self.s2 = 0.0;
        } else {
            self.n += 1;
        }

        self.power
    }
}

pub const LOW_FREQ: [GoertzelCoeffs; 4] = [
    goertzel_coeff(697.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(770.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(852.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(941.0, SAMPLE_FREQ, WINDOW_SIZE),
];

pub const HIGH_FREQ: [GoertzelCoeffs; 4] = [
    goertzel_coeff(1209.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(1336.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(1477.0, SAMPLE_FREQ, WINDOW_SIZE),
    goertzel_coeff(1633.0, SAMPLE_FREQ, WINDOW_SIZE),
];

pub const DTMF_TABLE: [[char; 4]; 4] = [
    ['1', '2', '3', 'A'],
    ['4', '5', '6', 'B'],
    ['7', '8', '9', 'C'],
    ['*', '0', '#', 'D'],
];

/// Returns `(winner_index, winner_power, second_best_power)` for a band.
pub fn band_stats(powers: &[f32; 4]) -> (usize, f32, f32) {
    let (wi, &wp) = powers
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.partial_cmp(b).unwrap())
        .unwrap();
    let second = powers
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != wi)
        .map(|(_, &v)| v)
        .fold(f32::NEG_INFINITY, f32::max);
    (wi, wp, second)
}

pub const MAX_TWIST_LINEAR: f32 = 3.981;

pub fn detect_key(low: &[f32; 4], high: &[f32; 4]) -> Option<char> {
    let (li, lp, ls) = band_stats(low);
    let (hi, hp, hs) = band_stats(high);

    if lp < LOW_THRESHOLD {
        return None;
    }
    if hp < HIGH_THRESHOLD {
        return None;
    }

    if lp < ls * REJECTION_RATIO {
        return None;
    }
    if hp < hs * REJECTION_RATIO {
        return None;
    }

    if lp > hp * MAX_TWIST_LINEAR {
        return None; // reverse twist too large
    }
    if hp > lp * MAX_TWIST_LINEAR {
        return None; // forward twist too large
    }

    Some(DTMF_TABLE[li][hi])
}
