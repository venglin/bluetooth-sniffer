//! Oversampled polyphase filter bank (PFB) channelizer.
//!
//! The wideband input (sample rate `fs`) is split into `M = fs / spacing`
//! channels spaced `spacing` Hz apart. Each channel is delivered at
//! `spacing * os` samples/s (os = oversampling factor, 2 by default), which
//! gives the 1 MHz Bluetooth channels 2 samples per symbol and enough
//! bandwidth for the wider LE signals.
//!
//! For output time `t` (index of the newest input sample in the window):
//!
//! ```text
//! y_k[t] = sum_l h[l] x[t-l] e^{-j 2 pi k (t-l) / M}
//!        = e^{-j 2 pi k t / M} * IDFT_M{ u_m },  u_m = sum_p h[pM+m] x[t-pM-m]
//! ```
//!
//! i.e. one length-L dot product folded into M partial sums, one M-point
//! inverse FFT and a per-channel phase rotation every `M / os` inputs.
//!
//! Each output depends only on its own input window, so a block is split
//! into consecutive runs of outputs that are computed on several threads of
//! the rayon pool ([`set_threads`](Channelizer::set_threads)) and
//! concatenated in order.

use super::filter;
use num_complex::Complex32;
use rayon::prelude::*;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Prototype filter -6 dB cutoff in channel spacings.
pub const CUTOFF_SPACINGS: f64 = 0.7;

/// Outputs per thread below which a block is not split further: handing a
/// task to the thread pool costs about as much as a few outputs.
const MIN_OUTPUTS_PER_THREAD: usize = 512;

/// Buffers of one filter-bank thread.
struct Worker {
    acc_re: Vec<f32>,
    acc_im: Vec<f32>,
    /// FFT inputs of up to [`BATCH`] outputs, M values each.
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    /// Outputs per selected channel.
    out: Vec<Vec<Complex32>>,
}

/// Outputs whose FFTs are computed in one call: rustfft then vectorises
/// across them, and the buffer (BATCH * M values) stays in the L2 cache.
const BATCH: usize = 128;

impl Worker {
    fn new(m: usize, scratch_len: usize) -> Self {
        Self {
            acc_re: vec![0.0; m],
            acc_im: vec![0.0; m],
            buf: vec![Complex32::new(0.0, 0.0); m * BATCH],
            scratch: vec![Complex32::new(0.0, 0.0); scratch_len],
            out: Vec::new(),
        }
    }
}

/// Read-only state shared by the filter-bank threads.
struct Shared<'a> {
    m: usize,
    decim: usize,
    taps_rev: &'a [f32],
    re: &'a [f32],
    im: &'a [f32],
    base: u64,
    fft: &'a dyn Fft<f32>,
    twiddle: &'a [Complex32],
    selected: &'a [usize],
    /// The CPU supports AVX2 and FMA.
    #[cfg(target_arch = "x86_64")]
    avx2: bool,
}

/// Polyphase fold of one input window: `acc[j] = sum_p h[pM + j] x[pM + j]`
/// for the real and the imaginary part.
#[inline(always)]
fn fold_portable(taps: &[f32], xr: &[f32], xi: &[f32], acc_re: &mut [f32], acc_im: &mut [f32]) {
    let m = acc_re.len();
    acc_re.fill(0.0);
    acc_im.fill(0.0);
    for ((tp, r), q) in taps
        .chunks_exact(m)
        .zip(xr.chunks_exact(m))
        .zip(xi.chunks_exact(m))
    {
        // zipped slices: no bounds checks, so the loop vectorises
        for (((ar, ai), &t), (&vr, &vi)) in acc_re
            .iter_mut()
            .zip(acc_im.iter_mut())
            .zip(tp)
            .zip(r.iter().zip(q))
        {
            *ar += t * vr;
            *ai += t * vi;
        }
    }
}

/// [`fold_portable`] compiled for AVX2 with fused multiply-add: 8 lanes
/// instead of the baseline's 4, and one instruction per multiply-add.
///
/// # Safety
/// The CPU must support AVX2 and FMA. (`unsafe fn` rather than a safe
/// `#[target_feature]` function keeps the crate building with Rust 1.85.)
#[cfg(target_arch = "x86_64")]
#[target_feature(enable = "avx2,fma")]
unsafe fn fold_avx2(taps: &[f32], xr: &[f32], xi: &[f32], acc_re: &mut [f32], acc_im: &mut [f32]) {
    let m = acc_re.len();
    acc_re.fill(0.0);
    acc_im.fill(0.0);
    for ((tp, r), q) in taps
        .chunks_exact(m)
        .zip(xr.chunks_exact(m))
        .zip(xi.chunks_exact(m))
    {
        for (((ar, ai), &t), (&vr, &vi)) in acc_re
            .iter_mut()
            .zip(acc_im.iter_mut())
            .zip(tp)
            .zip(r.iter().zip(q))
        {
            *ar = t.mul_add(vr, *ar);
            *ai = t.mul_add(vi, *ai);
        }
    }
}

fn fold(sh: &Shared, xr: &[f32], xi: &[f32], acc_re: &mut [f32], acc_im: &mut [f32]) {
    #[cfg(target_arch = "x86_64")]
    if sh.avx2 {
        // SAFETY: the CPU supports AVX2 and FMA (checked at construction).
        unsafe { fold_avx2(sh.taps_rev, xr, xi, acc_re, acc_im) };
        return;
    }
    fold_portable(sh.taps_rev, xr, xi, acc_re, acc_im);
}

/// Compute `count` outputs, the first one for the window ending at input
/// sample `t0`, into `w.out`.
fn run_outputs(sh: &Shared, w: &mut Worker, t0: u64, count: usize) {
    let (m, l) = (sh.m, sh.taps_rev.len());
    w.out.resize_with(sh.selected.len(), Vec::new);
    for o in &mut w.out {
        o.clear();
        o.reserve(count);
    }
    let mut done = 0;
    while done < count {
        let n = BATCH.min(count - done);
        let tb = t0 + (done * sh.decim) as u64;
        for i in 0..n {
            let t = tb + (i * sh.decim) as u64;
            let s = (t + 1 - l as u64 - sh.base) as usize;
            let xr = &sh.re[s..s + l];
            let xi = &sh.im[s..s + l];
            fold(sh, xr, xi, &mut w.acc_re, &mut w.acc_im);
            // u_m = acc[M-1-m]
            let u = &mut w.buf[i * m..(i + 1) * m];
            for (mm, v) in u.iter_mut().enumerate() {
                *v = Complex32::new(w.acc_re[m - 1 - mm], w.acc_im[m - 1 - mm]);
            }
        }
        // one call transforms all n consecutive M-point blocks
        sh.fft
            .process_with_scratch(&mut w.buf[..n * m], &mut w.scratch);
        // channel by channel, so each output vector is written sequentially;
        // the rotation index advances by the decimation (no division)
        let r0 = (tb % m as u64) as usize;
        for (o, &k) in w.out.iter_mut().zip(sh.selected) {
            let tw = &sh.twiddle[k * m..(k + 1) * m];
            let mut r = r0;
            o.extend(w.buf[..n * m].chunks_exact(m).map(|u| {
                let v = u[k] * tw[r];
                r += sh.decim;
                if r >= m {
                    r -= m;
                }
                v
            }));
        }
        done += n;
    }
}

#[cfg(target_arch = "x86_64")]
fn cpu_has_avx2() -> bool {
    std::is_x86_feature_detected!("avx2") && std::is_x86_feature_detected!("fma")
}

pub struct Channelizer {
    m: usize,
    decim: usize,
    taps_rev: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    /// Absolute index of `re[0]`.
    base: u64,
    /// Absolute index of the newest sample of the next output window.
    next_t: u64,
    fft: Arc<dyn Fft<f32>>,
    scratch_len: usize,
    workers: Vec<Worker>,
    /// Threads a block may be split across.
    threads: usize,
    /// The CPU supports AVX2 and FMA (used for the polyphase fold).
    #[cfg(target_arch = "x86_64")]
    avx2: bool,
    /// twiddle[k * m + r] = e^{-j 2 pi k r / M}
    twiddle: Vec<Complex32>,
    /// PFB bins (0..M) to output, in output order.
    selected: Vec<usize>,
    dc_re: f32,
    dc_im: f32,
    dc_init: bool,
    /// Keep consumed input until [`trim`](Self::trim) is called, so that
    /// [`input`](Self::input) can serve recent history.
    keep_input: bool,
}

impl Channelizer {
    /// * `m` - number of channels (input rate / channel spacing)
    /// * `os` - oversampling factor; must divide `m`
    /// * `taps_per_branch` - prototype filter length is `m * taps_per_branch`
    /// * `selected` - PFB bins to produce (bin k is centred at `+k * spacing`,
    ///   bins >= m/2 represent negative frequencies)
    pub fn new(m: usize, os: usize, taps_per_branch: usize, selected: Vec<usize>) -> Self {
        assert!(
            m >= 2 && os >= 1 && m % os == 0,
            "oversampling must divide M"
        );
        let l = m * taps_per_branch;
        // -6 dB at +-0.7 channel spacings: wide enough for the EDR (DPSK,
        // root-raised-cosine 0.4) spectrum. The GFSK demodulator narrows the
        // band further to +-0.6 MHz, which the benchmark shows is best for
        // LE and BR GFSK.
        let cutoff = CUTOFF_SPACINGS / m as f64;
        let proto = filter::lowpass(l, cutoff, filter::kaiser_beta(65.0));
        let taps_rev: Vec<f32> = proto.iter().rev().copied().collect();
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_inverse(m);
        let scratch_len = fft.get_inplace_scratch_len();
        let mut twiddle = Vec::with_capacity(m * m);
        for k in 0..m {
            for r in 0..m {
                let ph = -2.0 * std::f64::consts::PI * (k * r) as f64 / m as f64;
                twiddle.push(Complex32::new(ph.cos() as f32, ph.sin() as f32));
            }
        }
        for &k in &selected {
            assert!(k < m);
        }
        Self {
            m,
            decim: m / os,
            taps_rev,
            re: Vec::new(),
            im: Vec::new(),
            base: 0,
            next_t: (l - 1) as u64,
            fft,
            scratch_len,
            workers: vec![Worker::new(m, scratch_len)],
            threads: 1,
            #[cfg(target_arch = "x86_64")]
            avx2: cpu_has_avx2(),
            twiddle,
            selected,
            dc_re: 0.0,
            dc_im: 0.0,
            dc_init: false,
            keep_input: false,
        }
    }

    /// Split large blocks into up to `n` parts for the rayon thread pool
    /// (1 = this thread only).
    pub fn set_threads(&mut self, n: usize) {
        self.threads = n.max(1);
        while self.workers.len() < self.threads {
            self.workers.push(Worker::new(self.m, self.scratch_len));
        }
    }

    /// When set, [`process`](Self::process) keeps the input it has consumed
    /// (DC removed) until the owner calls [`trim`](Self::trim).
    pub fn set_keep_input(&mut self, keep: bool) {
        self.keep_input = keep;
    }

    /// Drop buffered input older than `history` samples before the current
    /// filter window.
    pub fn trim(&mut self, history: usize) {
        let l = self.taps_rev.len() as u64;
        let keep_from = (self.next_t + 1 - l).saturating_sub(history as u64);
        if keep_from > self.base {
            let drop = ((keep_from - self.base) as usize).min(self.re.len());
            self.re.drain(..drop);
            self.im.drain(..drop);
            self.base += drop as u64;
        }
    }

    /// Buffered input: absolute index of the first sample and the I and Q
    /// components (DC removed). With [`set_keep_input`](Self::set_keep_input)
    /// it reaches back to the last [`trim`](Self::trim), except after a
    /// [`skip`](Self::skip).
    pub fn input(&self) -> (u64, &[f32], &[f32]) {
        (self.base, &self.re, &self.im)
    }

    /// Absolute input index at the centre of the filter window of channel
    /// output `j` (the input time an output sample represents).
    pub fn output_center(&self, j: u64) -> f64 {
        j as f64 * self.decim as f64 + self.delay_samples()
    }

    /// Input samples per channel output sample.
    pub fn decimation(&self) -> usize {
        self.decim
    }

    pub fn num_outputs(&self) -> usize {
        self.selected.len()
    }

    /// Change the PFB bins to produce (after a retune). Buffered input and
    /// filter history are kept; call [`skip`](Self::skip) to drop them.
    pub fn set_selected(&mut self, selected: Vec<usize>) {
        for &k in &selected {
            assert!(k < self.m);
        }
        self.selected = selected;
    }

    /// Forget the DC offset estimate (after a retune).
    pub fn reset_dc(&mut self) {
        self.dc_init = false;
    }

    /// Channel-rate index of the next output sample. Output `j` covers the
    /// input window ending at input sample `L - 1 + j * decimation`.
    pub fn next_output_index(&self) -> u64 {
        (self.next_t + 1 - self.taps_rev.len() as u64) / self.decim as u64
    }

    /// Filter group delay in input samples.
    pub fn delay_samples(&self) -> f64 {
        (self.taps_rev.len() as f64 - 1.0) / 2.0
    }

    /// Append `n` samples, sample `i` given by `get(i)`, and remove the DC
    /// offset. Large blocks are converted on the rayon pool.
    fn append<F>(&mut self, n: usize, get: F)
    where
        F: Fn(usize) -> (f32, f32) + Sync,
    {
        const CHUNK: usize = 16_384;
        let start = self.re.len();
        self.re.resize(start + n, 0.0);
        self.im.resize(start + n, 0.0);
        let fill = |(c, (re, im)): (usize, (&mut [f32], &mut [f32]))| {
            let (mut sr, mut si) = (0f32, 0f32);
            for (j, (r, q)) in re.iter_mut().zip(im.iter_mut()).enumerate() {
                let (x, y) = get(c * CHUNK + j);
                *r = x;
                *q = y;
                sr += x;
                si += y;
            }
            (sr as f64, si as f64)
        };
        let (re, im) = (&mut self.re[start..], &mut self.im[start..]);
        let sums: Vec<(f64, f64)> = if n >= 4 * CHUNK && self.threads > 1 {
            re.par_chunks_mut(CHUNK)
                .zip(im.par_chunks_mut(CHUNK))
                .enumerate()
                .map(fill)
                .collect()
        } else {
            re.chunks_mut(CHUNK)
                .zip(im.chunks_mut(CHUNK))
                .enumerate()
                .map(fill)
                .collect()
        };
        let (sr, si) = sums
            .iter()
            .fold((0.0, 0.0), |(a, b), &(x, y)| (a + x, b + y));
        self.remove_dc(start, sr, si);
    }

    /// Update the DC estimate with the mean of the samples from `start` on
    /// (their sums are `sr`, `si`) and subtract it from them.
    fn remove_dc(&mut self, start: usize, sr: f64, si: f64) {
        let n = self.re.len() - start;
        if n == 0 {
            return;
        }
        let (mr, mi) = ((sr / n as f64) as f32, (si / n as f64) as f32);
        if !self.dc_init {
            self.dc_re = mr;
            self.dc_im = mi;
            self.dc_init = true;
        } else {
            self.dc_re += 0.2 * (mr - self.dc_re);
            self.dc_im += 0.2 * (mi - self.dc_im);
        }
        let (dr, di) = (self.dc_re, self.dc_im);
        let sub = |(re, im): (&mut [f32], &mut [f32])| {
            re.iter_mut().for_each(|v| *v -= dr);
            im.iter_mut().for_each(|v| *v -= di);
        };
        let (re, im) = (&mut self.re[start..], &mut self.im[start..]);
        if n >= 65_536 && self.threads > 1 {
            re.par_chunks_mut(16_384)
                .zip(im.par_chunks_mut(16_384))
                .for_each(sub);
        } else {
            sub((re, im));
        }
    }

    /// Append interleaved signed 8-bit I/Q (HackRF native format).
    pub fn push_ci8(&mut self, raw: &[u8]) {
        self.append(raw.len() / 2, |i| {
            (
                (raw[2 * i] as i8) as f32 * (1.0 / 128.0),
                (raw[2 * i + 1] as i8) as f32 * (1.0 / 128.0),
            )
        });
    }

    /// Append complex float samples.
    pub fn push_cf32(&mut self, samples: &[Complex32]) {
        self.append(samples.len(), |i| (samples[i].re, samples[i].im));
    }

    /// Advance the absolute time by `n` missing input samples (e.g. after a
    /// dropped USB buffer). Filter history is discarded.
    pub fn skip(&mut self, n: u64) {
        let end = self.base + self.re.len() as u64 + n;
        self.re.clear();
        self.im.clear();
        self.base = end;
        let l = self.taps_rev.len() as u64;
        // realign so that outputs stay on the same decimation grid
        let first = end + l - 1;
        let d = self.decim as u64;
        self.next_t = first.div_ceil(d) * d + (self.next_t % d);
        if self.next_t < first {
            self.next_t += d;
        }
    }

    /// Run the filter bank over all buffered input. Output samples for the
    /// i-th selected channel are appended to `out[i]`. Returns the absolute
    /// output-sample index of the first sample produced (in channel-rate
    /// units, i.e. input index / decimation).
    pub fn process(&mut self, out: &mut [Vec<Complex32>]) -> u64 {
        assert_eq!(out.len(), self.selected.len());
        let decim = self.decim as u64;
        let first_out = self.next_t / decim;
        let end = self.base + self.re.len() as u64;
        let count = if self.next_t < end {
            ((end - 1 - self.next_t) / decim + 1) as usize
        } else {
            0
        };
        if count > 0 {
            let sh = Shared {
                m: self.m,
                decim: self.decim,
                taps_rev: &self.taps_rev,
                re: &self.re,
                im: &self.im,
                base: self.base,
                fft: &*self.fft,
                twiddle: &self.twiddle,
                selected: &self.selected,
                #[cfg(target_arch = "x86_64")]
                avx2: self.avx2,
            };
            let k = self.threads.min(count / MIN_OUTPUTS_PER_THREAD).max(1);
            let per = count.div_ceil(k);
            let t0 = self.next_t;
            let workers = &mut self.workers[..k];
            if k == 1 {
                run_outputs(&sh, &mut workers[0], t0, count);
            } else {
                workers.par_iter_mut().enumerate().for_each(|(i, w)| {
                    let start = i * per;
                    let n = per.min(count.saturating_sub(start));
                    run_outputs(&sh, w, t0 + start as u64 * decim, n);
                });
            }
            for w in workers.iter_mut() {
                for (o, wo) in out.iter_mut().zip(w.out.iter_mut()) {
                    o.append(wo);
                }
            }
            self.next_t += count as u64 * decim;
        }
        // Drop samples no longer needed.
        if !self.keep_input {
            self.trim(0);
        }
        first_out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(fs: f64, f: f64, n: usize) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let ph = 2.0 * std::f64::consts::PI * f * i as f64 / fs;
                Complex32::new(ph.cos() as f32, ph.sin() as f32) * 0.5
            })
            .collect()
    }

    /// Splitting a block across threads gives exactly the single-threaded
    /// output, including across block boundaries.
    #[test]
    fn threads_give_identical_output() {
        let fs = 20e6;
        let sel = vec![0, 3, 7, 13, 19];
        let x: Vec<Complex32> = tone(fs, 3.2e6, 120_000)
            .iter()
            .zip(tone(fs, -6.9e6, 120_000))
            .map(|(a, b)| a + b)
            .collect();
        let run = |threads: usize| {
            let mut ch = Channelizer::new(20, 2, 16, sel.clone());
            ch.set_threads(threads);
            let mut out = vec![Vec::new(); sel.len()];
            ch.push_cf32(&x[..70_001]);
            ch.process(&mut out);
            ch.push_cf32(&x[70_001..]);
            ch.process(&mut out);
            out
        };
        let one = run(1);
        let four = run(4);
        // windows ending at L - 1 = 319, 329, ... 119_999
        assert_eq!(one[0].len(), (120_000 - 320) / 10 + 1);
        assert_eq!(one, four);
    }

    /// A tone 3.2 MHz above centre must appear in bin 3 at +200 kHz and be
    /// strongly attenuated in its neighbours.
    #[test]
    fn tone_lands_in_right_channel() {
        let fs = 20e6;
        let m = 20;
        let sel = vec![2, 3, 4, 17];
        let mut ch = Channelizer::new(m, 2, 16, sel.clone());
        let x = tone(fs, 3.2e6, 40_000);
        ch.push_cf32(&x[..17_000]);
        let mut out = vec![Vec::new(); sel.len()];
        ch.process(&mut out);
        ch.push_cf32(&x[17_000..]);
        ch.process(&mut out);
        let power = |v: &Vec<Complex32>| {
            v[200..].iter().map(|c| c.norm_sqr()).sum::<f32>() / (v.len() - 200) as f32
        };
        let p: Vec<f32> = out.iter().map(power).collect();
        assert!((p[1] - 0.25).abs() < 0.02, "in-band power {}", p[1]);
        assert!(p[0] < 1e-4 && p[3] < 1e-6, "leakage {:?}", p);
        // the bin-3 output must be a +200 kHz tone at 2 Msps
        let o = &out[1];
        let mut acc = Complex32::new(0.0, 0.0);
        for i in 201..o.len() {
            acc += o[i] * o[i - 1].conj();
        }
        let f = acc.arg() as f64 / (2.0 * std::f64::consts::PI) * 2e6;
        assert!((f - 200e3).abs() < 1e3, "freq {f}");
    }
}
