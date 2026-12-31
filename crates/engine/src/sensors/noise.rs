// SPDX-License-Identifier: Apache-2.0
//! Random values for the sensors' noise. Each is a function of a seed, a
//! stream, a sample number and a channel, never of a running generator: the
//! same sample gives the same bits whatever was asked before, after a pause or
//! a snapshot, in any run.

/// Standard normal deviate: the Box-Muller transform of two uniforms.
pub(crate) fn gaussian(seed: u64, stream: u64, n: u64, channel: u64) -> f64 {
    let (u, v) = (
        uniform(seed, stream, n, channel, 0),
        uniform(seed, stream, n, channel, 1),
    );
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
}

/// Uniform in (0, 1).
pub(crate) fn uniform(seed: u64, stream: u64, n: u64, channel: u64, draw: u64) -> f64 {
    let mut z = mix(seed);
    for part in [stream, n, channel << 1 | draw] {
        z = mix(z ^ part);
    }
    ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
}

/// The finaliser of splitmix64: every input bit moves every output bit.
fn mix(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}
