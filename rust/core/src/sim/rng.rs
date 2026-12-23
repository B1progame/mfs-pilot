//! numpy's `default_rng(seed)` (SeedSequence + PCG64 + ziggurat), so the fake sim draws the same
//! turbulence and sensor noise as the Python one for the same seed.

use std::sync::OnceLock;

const MULT: u128 = 0x2360_ED05_1FC6_5DA4_4385_DF64_9FCC_F645;

pub(crate) struct Rng {
    state: u128,
    inc: u128,
}

fn hashmix(value: u32, hc: &mut u32) -> u32 {
    let mut v = value ^ *hc;
    *hc = hc.wrapping_mul(0x931e_8875);
    v = v.wrapping_mul(*hc);
    v ^ (v >> 16)
}

fn mix(x: u32, y: u32) -> u32 {
    let r = 0xca01_f9dd_u32.wrapping_mul(x).wrapping_sub(0x4973_f715_u32.wrapping_mul(y));
    r ^ (r >> 16)
}

fn seed_words(seed: u64) -> [u64; 4] {
    let ent = [seed as u32, (seed >> 32) as u32];
    let mut pool = [0u32; 4];
    let mut hc = 0x43b0_d7e5_u32;
    for (i, p) in pool.iter_mut().enumerate() {
        *p = hashmix(ent.get(i).copied().unwrap_or(0), &mut hc);
    }
    for src in 0..4 {
        for dst in 0..4 {
            if src != dst {
                let h = hashmix(pool[src], &mut hc);
                pool[dst] = mix(pool[dst], h);
            }
        }
    }
    let mut hc = 0x8b51_f9dd_u32;
    let mut out = [0u32; 8];
    for (i, o) in out.iter_mut().enumerate() {
        let mut d = pool[i % 4] ^ hc;
        hc = hc.wrapping_mul(0x58f3_8ded);
        d = d.wrapping_mul(hc);
        *o = d ^ (d >> 16);
    }
    std::array::from_fn(|i| u64::from(out[2 * i]) | u64::from(out[2 * i + 1]) << 32)
}

const ZIG_R: f64 = 3.654_152_885_361_009;
const ZIG_V: f64 = 0.004_928_673_233_997_087;

struct Zig {
    ki: [u64; 256],
    wi: [f64; 256],
    fi: [f64; 256],
}

/// The standard Marsaglia-Tsang table construction (numpy ships these as constants).
fn zig() -> &'static Zig {
    static Z: OnceLock<Zig> = OnceLock::new();
    Z.get_or_init(|| {
        let m = (1u64 << 52) as f64;
        let (mut dn, mut tn) = (ZIG_R, ZIG_R);
        let mut z = Zig { ki: [0; 256], wi: [0.0; 256], fi: [0.0; 256] };
        let q = ZIG_V / (-0.5 * dn * dn).exp();
        z.ki[0] = ((dn / q) * m) as u64;
        z.wi[0] = q / m;
        z.wi[255] = dn / m;
        z.fi[0] = 1.0;
        z.fi[255] = (-0.5 * dn * dn).exp();
        for i in (1..255).rev() {
            dn = (-2.0 * (ZIG_V / dn + (-0.5 * dn * dn).exp()).ln()).sqrt();
            z.ki[i + 1] = ((dn / tn) * m) as u64;
            tn = dn;
            z.fi[i] = (-0.5 * dn * dn).exp();
            z.wi[i] = dn / m;
        }
        z
    })
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        let w = seed_words(seed);
        let init = u128::from(w[0]) << 64 | u128::from(w[1]);
        let seq = u128::from(w[2]) << 64 | u128::from(w[3]);
        let mut r = Rng { state: 0, inc: (seq << 1) | 1 };
        r.step();
        r.state = r.state.wrapping_add(init);
        r.step();
        r
    }

    fn step(&mut self) {
        self.state = self.state.wrapping_mul(MULT).wrapping_add(self.inc);
    }

    fn next_u64(&mut self) -> u64 {
        self.step();
        let x = (self.state >> 64) as u64 ^ self.state as u64;
        x.rotate_right((self.state >> 122) as u32)
    }

    /// `rng.random()`
    pub fn random(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// `rng.normal()`
    pub fn normal(&mut self) -> f64 {
        let z = zig();
        loop {
            let mut r = self.next_u64();
            let idx = (r & 0xff) as usize;
            r >>= 8;
            let negative = r & 1 == 1;
            let rabs = (r >> 1) & 0x000f_ffff_ffff_ffff;
            let mut x = rabs as f64 * z.wi[idx];
            if negative {
                x = -x;
            }
            if rabs < z.ki[idx] {
                return x;
            }
            if idx == 0 {
                loop {
                    let xx = -(1.0 / ZIG_R) * (-self.random()).ln_1p();
                    let yy = -(-self.random()).ln_1p();
                    if yy + yy > xx * xx {
                        return if (rabs >> 8) & 1 == 1 { -(ZIG_R + xx) } else { ZIG_R + xx };
                    }
                }
            } else if (z.fi[idx - 1] - z.fi[idx]) * self.random() + z.fi[idx] < (-0.5 * x * x).exp() {
                return x;
            }
        }
    }
}
