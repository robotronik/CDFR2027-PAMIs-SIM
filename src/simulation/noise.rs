// Sensor noise from a fixed seed: the same match plays the same way every time

use std::f32::consts::TAU;

pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    // SplitMix64, in (0, 1]
    pub fn uniform(&mut self) -> f32 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut bits = self.0;
        bits = (bits ^ (bits >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        bits = (bits ^ (bits >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        bits ^= bits >> 31;
        ((bits >> 40) + 1) as f32 / (1u64 << 24) as f32
    }

    // Box-Muller
    pub fn gaussian(&mut self, deviation: f32) -> f32 {
        let radius = (-2.0 * self.uniform().ln()).sqrt();
        deviation * radius * (TAU * self.uniform()).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_has_the_deviation_asked_and_repeats_from_its_seed() {
        let mut noise = Noise::new(1);
        let values: Vec<_> = (0..10_000).map(|_| noise.gaussian(9.0)).collect();
        let mean = values.iter().sum::<f32>() / values.len() as f32;
        let variance = values.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / values.len() as f32;
        assert!(mean.abs() < 0.3 && (variance.sqrt() - 9.0).abs() < 0.3, "{mean} {variance}");
        assert_eq!(Noise::new(1).gaussian(9.0), values[0]);
    }
}
