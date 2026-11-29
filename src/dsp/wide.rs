//! Wide channel extraction around a detected burst, for the LE 2M PHY.
//!
//! The filter-bank channels are 1 MHz wide at 2 Msps, too narrow for the
//! 2 Msym/s LE 2M PHY. For bursts on LE channels the DSP thread re-filters
//! the buffered wideband input instead: it shifts the channel to baseband,
//! low-pass filters it to +-[`WIDE_CUTOFF_HZ`] and decimates to
//! [`WIDE_RATE`], i.e. 2 samples per 2M symbol.
//!
//! The filter is zero-phase: output sample `i` represents input sample
//! `n0 + i * decimation` exactly, so timestamps need no delay correction.
//! Only the bursts are filtered, which costs far less than a second filter
//! bank running all the time.

use super::filter;
use num_complex::Complex32;

/// Output sample rate (samples/s): 2 samples per LE 2M symbol.
pub const WIDE_RATE: f64 = 4e6;
/// One-sided -6 dB bandwidth of the wide channel filter. The LE 2M GFSK
/// signal (+-500 kHz deviation, BT 0.5) occupies about +-1.1 MHz.
pub const WIDE_CUTOFF_HZ: f64 = 1.2e6;

pub struct WideExtractor {
    /// Filter-bank bins per input bandwidth (input rate / 1 MHz).
    m: usize,
    decim: usize,
    /// Prototype low-pass taps, odd length, centre tap at `half`.
    taps: Vec<f32>,
    half: usize,
    /// Bin-shifted taps per filter-bank bin (real and imaginary parts),
    /// built on first use. Tap `i` multiplies input `n - half + i`:
    /// `h[i] * e^{+j 2 pi k (half - i) / m}`.
    shifted: Vec<Option<(Vec<f32>, Vec<f32>)>>,
    /// `rot[r] = e^{-j 2 pi r / m}`.
    rot: Vec<Complex32>,
}

impl WideExtractor {
    /// Extractor for an input sampled at `fs` (a whole number of MHz).
    /// Returns `None` when `fs` is not a multiple of [`WIDE_RATE`].
    pub fn new(fs: f64) -> Option<Self> {
        let ratio = fs / WIDE_RATE;
        if ratio < 1.0 || (ratio - ratio.round()).abs() > 1e-9 {
            return None;
        }
        let decim = ratio.round() as usize;
        let m = (fs / 1e6).round() as usize;
        // About 3 taps per MHz of input bandwidth: a 1.2 MHz transition band
        // centred on the cutoff, so that the stop band begins below 2 MHz and
        // nothing aliases into the channel after decimation.
        let num_taps = 3 * m + 1;
        let taps = filter::lowpass(num_taps, WIDE_CUTOFF_HZ / fs, filter::kaiser_beta(60.0));
        let rot = (0..m)
            .map(|r| {
                let ph = -2.0 * std::f64::consts::PI * r as f64 / m as f64;
                Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        Some(Self {
            m,
            decim,
            half: num_taps / 2,
            taps,
            shifted: vec![None; m],
            rot,
        })
    }

    /// Input samples per output sample.
    pub fn decimation(&self) -> usize {
        self.decim
    }

    /// Input samples needed on each side of an output sample.
    pub fn half_len(&self) -> usize {
        self.half
    }

    fn shifted_taps(&mut self, bin: usize) -> &(Vec<f32>, Vec<f32>) {
        let (m, half) = (self.m, self.half as i64);
        let taps = &self.taps;
        self.shifted[bin].get_or_insert_with(|| {
            taps.iter()
                .enumerate()
                .map(|(i, &h)| {
                    let l = half - i as i64;
                    let ph = 2.0 * std::f64::consts::PI * (bin as i64 * l) as f64 / m as f64;
                    (h * ph.cos() as f32, h * ph.sin() as f32)
                })
                .unzip()
        })
    }

    /// Filter `count` output samples of filter-bank bin `bin` (centred at
    /// `+bin` MHz, bins >= m/2 negative). Output sample `i` represents input
    /// sample `n0 + i * decimation`. `input` is `(index of re[0], re, im)` as
    /// returned by [`Channelizer::input`](super::channelizer::Channelizer::input).
    /// Returns `None` if the needed input is not buffered.
    pub fn extract(
        &mut self,
        input: (u64, &[f32], &[f32]),
        bin: usize,
        n0: u64,
        count: usize,
    ) -> Option<Vec<Complex32>> {
        let (base, re, im) = input;
        let (half, decim, m) = (self.half as u64, self.decim as u64, self.m as u64);
        if count == 0 || bin >= self.m || n0 < base + half {
            return None;
        }
        let last = n0 + (count as u64 - 1) * decim;
        if last + half >= base + re.len() as u64 {
            return None;
        }
        let (gr, gi) = self.shifted_taps(bin).clone();
        let len = gr.len();
        let mut out = Vec::with_capacity(count);
        for i in 0..count as u64 {
            let n = n0 + i * decim;
            let s = (n - half - base) as usize;
            let (xr, xi) = (&re[s..s + len], &im[s..s + len]);
            // eight independent accumulators so that the loop vectorises
            let (mut ar, mut ai) = ([0f32; 8], [0f32; 8]);
            let chunks = gr
                .chunks_exact(8)
                .zip(gi.chunks_exact(8))
                .zip(xr.chunks_exact(8))
                .zip(xi.chunks_exact(8));
            for (((tr, ti), vr), vi) in chunks {
                for j in 0..8 {
                    ar[j] += tr[j] * vr[j] - ti[j] * vi[j];
                    ai[j] += tr[j] * vi[j] + ti[j] * vr[j];
                }
            }
            let (mut sr, mut si) = (ar.iter().sum::<f32>(), ai.iter().sum::<f32>());
            for k in len - len % 8..len {
                sr += gr[k] * xr[k] - gi[k] * xi[k];
                si += gr[k] * xi[k] + gi[k] * xr[k];
            }
            let r = ((bin as u64 * n) % m) as usize;
            out.push(Complex32::new(sr, si) * self.rot[r]);
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(fs: f64, f: f64, n: usize) -> (Vec<f32>, Vec<f32>) {
        (0..n)
            .map(|i| {
                let ph = 2.0 * std::f64::consts::PI * f * i as f64 / fs;
                (0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32)
            })
            .unzip()
    }

    /// A tone 6.4 MHz above centre lands in bin 6 at +400 kHz with unity
    /// gain; a tone 3 MHz away from the channel is rejected.
    #[test]
    fn extracts_and_rejects() {
        let fs = 20e6;
        let mut w = WideExtractor::new(fs).unwrap();
        assert_eq!(w.decimation(), 5);
        let (re, im) = tone(fs, 6.4e6, 4000);
        let out = w.extract((0, &re, &im), 6, 1000, 400).unwrap();
        let p = out.iter().map(|c| c.norm_sqr()).sum::<f32>() / out.len() as f32;
        assert!((p - 0.25).abs() < 0.01, "in-band power {p}");
        let mut acc = Complex32::new(0.0, 0.0);
        for i in 1..out.len() {
            acc += out[i] * out[i - 1].conj();
        }
        let f = acc.arg() as f64 / (2.0 * std::f64::consts::PI) * WIDE_RATE;
        assert!((f - 400e3).abs() < 2e3, "freq {f}");
        // negative bin: -3 MHz is bin 17 of 20
        let (re, im) = tone(fs, -3.0e6, 4000);
        let out = w.extract((0, &re, &im), 17, 1000, 400).unwrap();
        let p = out.iter().map(|c| c.norm_sqr()).sum::<f32>() / out.len() as f32;
        assert!((p - 0.25).abs() < 0.01, "negative bin power {p}");
        let (re, im) = tone(fs, 3.0e6, 4000);
        let out = w.extract((0, &re, &im), 0, 1000, 400).unwrap();
        let p = out.iter().map(|c| c.norm_sqr()).sum::<f32>() / out.len() as f32;
        assert!(p < 0.25e-5, "out-of-band power {p}");
        // not buffered
        assert!(w.extract((500, &re, &im), 0, 400, 10).is_none());
        assert!(w.extract((0, &re, &im), 0, 3900, 100).is_none());
        assert!(WideExtractor::new(10e6).is_none());
    }
}
