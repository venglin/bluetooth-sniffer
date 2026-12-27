//! Ettus USRP receivers (B200/B210 and compatible boards) through the UHD C
//! API, loaded at run time like libhackrf.
//!
//! The library is not linked: the binary builds without UHD and works with
//! whichever UHD 4.x the user has installed (the Ettus installer or
//! radioconda on Windows, distribution packages on Linux, Homebrew on macOS).
//!
//! Every received buffer carries the device time of its first sample, so
//! lost samples (overflows) and the samples taken while the receiver
//! retunes are located exactly, not estimated from buffer counts.
//!
//! With a 1 PPS signal on the time input (e.g. from a GPS module), the same
//! device clock is compared with the pulses to measure the frequency error
//! of the reference oscillator, and the tuning is corrected (`--pps`).

use super::dynlib::DynLib;
use super::{IqBlock, IqSource, SourceStats, Sweep};
use anyhow::{Context, anyhow, bail};
use crossbeam_channel::{Sender, TrySendError};
use num_complex::Complex32;
use std::collections::VecDeque;
use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

type Usrp = *mut c_void;
type RxStreamer = *mut c_void;
type RxMetadata = *mut c_void;
type StringVector = *mut c_void;
type Err = c_int;

/// `uhd_stream_args_t`
#[repr(C)]
struct StreamArgs {
    cpu_format: *const c_char,
    otw_format: *const c_char,
    args: *const c_char,
    channel_list: *const usize,
    n_channels: c_int,
}

/// `uhd_stream_cmd_t`
#[repr(C)]
struct StreamCmd {
    stream_mode: c_int,
    num_samps: usize,
    stream_now: bool,
    time_spec_full_secs: i64,
    time_spec_frac_secs: f64,
}

/// `uhd_tune_request_t`
#[repr(C)]
struct TuneRequest {
    target_freq: f64,
    rf_freq_policy: c_int,
    rf_freq: f64,
    dsp_freq_policy: c_int,
    dsp_freq: f64,
    args: *const c_char,
}

/// `uhd_tune_result_t`
#[repr(C)]
#[derive(Default)]
struct TuneResult {
    clipped_rf_freq: f64,
    target_rf_freq: f64,
    actual_rf_freq: f64,
    target_dsp_freq: f64,
    actual_dsp_freq: f64,
}

const STREAM_MODE_START_CONTINUOUS: c_int = 97;
const STREAM_MODE_STOP_CONTINUOUS: c_int = 111;
const TUNE_POLICY_AUTO: c_int = 65;
/// Leave that stage as it is (`uhd::tune_request_t::POLICY_NONE`).
const TUNE_POLICY_NONE: c_int = 78;
const RX_ERROR_NONE: c_int = 0x0;
const RX_ERROR_TIMEOUT: c_int = 0x1;
const RX_ERROR_OVERFLOW: c_int = 0x8;

struct Api {
    _lib: DynLib,
    usrp_make: unsafe extern "C" fn(*mut Usrp, *const c_char) -> Err,
    usrp_free: unsafe extern "C" fn(*mut Usrp) -> Err,
    usrp_find: unsafe extern "C" fn(*const c_char, *mut StringVector) -> Err,
    usrp_last_error: unsafe extern "C" fn(Usrp, *mut c_char, usize) -> Err,
    usrp_get_mboard_name: unsafe extern "C" fn(Usrp, usize, *mut c_char, usize) -> Err,
    usrp_get_rx_stream: unsafe extern "C" fn(Usrp, *mut StreamArgs, RxStreamer) -> Err,
    usrp_set_rx_rate: unsafe extern "C" fn(Usrp, f64, usize) -> Err,
    usrp_get_rx_rate: unsafe extern "C" fn(Usrp, usize, *mut f64) -> Err,
    usrp_set_rx_freq: unsafe extern "C" fn(Usrp, *mut TuneRequest, usize, *mut TuneResult) -> Err,
    usrp_set_rx_gain: unsafe extern "C" fn(Usrp, f64, usize, *const c_char) -> Err,
    usrp_get_rx_gain: unsafe extern "C" fn(Usrp, usize, *const c_char, *mut f64) -> Err,
    usrp_set_rx_antenna: unsafe extern "C" fn(Usrp, *const c_char, usize) -> Err,
    usrp_set_rx_bandwidth: unsafe extern "C" fn(Usrp, f64, usize) -> Err,
    usrp_get_master_clock_rate: unsafe extern "C" fn(Usrp, usize, *mut f64) -> Err,
    usrp_get_time_now: unsafe extern "C" fn(Usrp, usize, *mut i64, *mut f64) -> Err,
    usrp_set_time_now: unsafe extern "C" fn(Usrp, i64, f64, usize) -> Err,
    usrp_get_time_last_pps: unsafe extern "C" fn(Usrp, usize, *mut i64, *mut f64) -> Err,
    usrp_set_time_source: unsafe extern "C" fn(Usrp, *const c_char, usize) -> Err,
    rx_streamer_make: unsafe extern "C" fn(*mut RxStreamer) -> Err,
    rx_streamer_free: unsafe extern "C" fn(*mut RxStreamer) -> Err,
    rx_streamer_recv: unsafe extern "C" fn(
        RxStreamer,
        *mut *mut c_void,
        usize,
        *mut RxMetadata,
        f64,
        bool,
        *mut usize,
    ) -> Err,
    rx_streamer_issue_stream_cmd: unsafe extern "C" fn(RxStreamer, *const StreamCmd) -> Err,
    rx_metadata_make: unsafe extern "C" fn(*mut RxMetadata) -> Err,
    rx_metadata_free: unsafe extern "C" fn(*mut RxMetadata) -> Err,
    rx_metadata_has_time_spec: unsafe extern "C" fn(RxMetadata, *mut bool) -> Err,
    rx_metadata_time_spec: unsafe extern "C" fn(RxMetadata, *mut i64, *mut f64) -> Err,
    rx_metadata_error_code: unsafe extern "C" fn(RxMetadata, *mut c_int) -> Err,
    string_vector_make: unsafe extern "C" fn(*mut StringVector) -> Err,
    string_vector_free: unsafe extern "C" fn(*mut StringVector) -> Err,
    string_vector_size: unsafe extern "C" fn(StringVector, *mut usize) -> Err,
    string_vector_at: unsafe extern "C" fn(StringVector, usize, *mut c_char, usize) -> Err,
    get_last_error: unsafe extern "C" fn(*mut c_char, usize) -> Err,
    get_version_string: unsafe extern "C" fn(*mut c_char, usize) -> Err,
    set_thread_priority: Option<unsafe extern "C" fn(f32, bool) -> Err>,
    path: String,
}

/// Candidate locations of the UHD library, most specific first. On Windows
/// the Ettus installer comes before PothosSDR, which bundles an older UHD
/// whose FPGA images may not match the installed ones.
fn candidate_paths(explicit: Option<&Path>) -> Vec<PathBuf> {
    let mut v = Vec::new();
    if let Some(p) = explicit {
        v.push(p.to_path_buf());
        return v;
    }
    if let Some(p) = std::env::var_os("UHD_LIB") {
        v.push(PathBuf::from(p));
    }
    let names: &[&str] = if cfg!(windows) {
        &["uhd.dll"]
    } else if cfg!(target_os = "macos") {
        &["libuhd.dylib"]
    } else {
        &["libuhd.so"]
    };
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            for n in names {
                v.push(dir.join(n));
            }
        }
    }
    if cfg!(windows) {
        let mut dirs = Vec::new();
        for var in ["ProgramFiles", "ProgramW6432"] {
            if let Some(p) = std::env::var_os(var) {
                dirs.push(PathBuf::from(p).join("UHD").join("bin"));
            }
        }
        dirs.push(PathBuf::from(r"C:\Program Files\UHD\bin"));
        if let Some(p) = std::env::var_os("CONDA_PREFIX") {
            dirs.push(PathBuf::from(p).join("Library").join("bin"));
        }
        if let Some(p) = std::env::var_os("USERPROFILE") {
            for env in ["radioconda", "miniforge3"] {
                dirs.push(PathBuf::from(&p).join(env).join("Library").join("bin"));
            }
        }
        dirs.push(PathBuf::from(r"C:\Program Files\PothosSDR\bin"));
        dirs.dedup();
        for d in dirs {
            v.push(d.join("uhd.dll"));
        }
        v.push(PathBuf::from("uhd.dll"));
    } else {
        // Distribution packages often ship only the versioned name
        // (libuhd.so.4.6.0) without the development symlink.
        let dirs: &[&str] = if cfg!(target_os = "macos") {
            &["/opt/homebrew/lib", "/usr/local/lib", "/opt/local/lib"]
        } else {
            &[
                "/usr/lib",
                "/usr/local/lib",
                "/usr/lib/x86_64-linux-gnu",
                "/usr/lib/aarch64-linux-gnu",
                "/usr/lib64",
            ]
        };
        for d in dirs {
            let mut found: Vec<PathBuf> = std::fs::read_dir(d)
                .into_iter()
                .flatten()
                .flatten()
                .map(|e| e.path())
                .filter(|p| {
                    p.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|n| n.starts_with("libuhd.so") || n.starts_with("libuhd."))
                        && p.extension().is_some_and(|e| e != "a")
                })
                .collect();
            found.sort();
            found.reverse();
            v.extend(found);
        }
        for n in names {
            v.push(PathBuf::from(n));
        }
    }
    v
}

fn read_string(f: impl FnOnce(*mut c_char, usize) -> Err) -> String {
    let mut buf = vec![0 as c_char; 1024];
    if f(buf.as_mut_ptr(), buf.len()) != 0 {
        return String::new();
    }
    unsafe { CStr::from_ptr(buf.as_ptr()) }
        .to_string_lossy()
        .trim()
        .to_string()
}

impl Api {
    fn load(explicit: Option<&Path>) -> anyhow::Result<Api> {
        let mut errors = Vec::new();
        for p in candidate_paths(explicit) {
            match DynLib::open(&p) {
                Ok(lib) => return Self::bind(lib, p.display().to_string()),
                Err(e) => errors.push(format!("  {}: {e}", p.display())),
            }
        }
        bail!(
            "could not load the UHD library. Install UHD (see README) or pass --uhd-lib / set \
             UHD_LIB. Tried:\n{}",
            errors.join("\n")
        )
    }

    fn bind(lib: DynLib, path: String) -> anyhow::Result<Api> {
        unsafe {
            macro_rules! sym {
                ($name:literal) => {
                    lib.get($name)
                        .with_context(|| format!("symbol {} missing in {}", $name, path))?
                };
            }
            Ok(Api {
                usrp_make: sym!("uhd_usrp_make"),
                usrp_free: sym!("uhd_usrp_free"),
                usrp_find: sym!("uhd_usrp_find"),
                usrp_last_error: sym!("uhd_usrp_last_error"),
                usrp_get_mboard_name: sym!("uhd_usrp_get_mboard_name"),
                usrp_get_rx_stream: sym!("uhd_usrp_get_rx_stream"),
                usrp_set_rx_rate: sym!("uhd_usrp_set_rx_rate"),
                usrp_get_rx_rate: sym!("uhd_usrp_get_rx_rate"),
                usrp_set_rx_freq: sym!("uhd_usrp_set_rx_freq"),
                usrp_set_rx_gain: sym!("uhd_usrp_set_rx_gain"),
                usrp_get_rx_gain: sym!("uhd_usrp_get_rx_gain"),
                usrp_set_rx_antenna: sym!("uhd_usrp_set_rx_antenna"),
                usrp_set_rx_bandwidth: sym!("uhd_usrp_set_rx_bandwidth"),
                usrp_get_master_clock_rate: sym!("uhd_usrp_get_master_clock_rate"),
                usrp_get_time_now: sym!("uhd_usrp_get_time_now"),
                usrp_set_time_now: sym!("uhd_usrp_set_time_now"),
                usrp_get_time_last_pps: sym!("uhd_usrp_get_time_last_pps"),
                usrp_set_time_source: sym!("uhd_usrp_set_time_source"),
                rx_streamer_make: sym!("uhd_rx_streamer_make"),
                rx_streamer_free: sym!("uhd_rx_streamer_free"),
                rx_streamer_recv: sym!("uhd_rx_streamer_recv"),
                rx_streamer_issue_stream_cmd: sym!("uhd_rx_streamer_issue_stream_cmd"),
                rx_metadata_make: sym!("uhd_rx_metadata_make"),
                rx_metadata_free: sym!("uhd_rx_metadata_free"),
                rx_metadata_has_time_spec: sym!("uhd_rx_metadata_has_time_spec"),
                rx_metadata_time_spec: sym!("uhd_rx_metadata_time_spec"),
                rx_metadata_error_code: sym!("uhd_rx_metadata_error_code"),
                string_vector_make: sym!("uhd_string_vector_make"),
                string_vector_free: sym!("uhd_string_vector_free"),
                string_vector_size: sym!("uhd_string_vector_size"),
                string_vector_at: sym!("uhd_string_vector_at"),
                get_last_error: sym!("uhd_get_last_error"),
                get_version_string: sym!("uhd_get_version_string"),
                set_thread_priority: lib.get("uhd_set_thread_priority"),
                path,
                _lib: lib,
            })
        }
    }

    /// WinUSB RAW_IO in use (Windows only; false if the library file cannot
    /// be examined or `UHD_USB_RAW_IO=0` turns it off).
    fn raw_io(&self) -> bool {
        cfg!(windows)
            && std::env::var_os("UHD_USB_RAW_IO").is_none_or(|v| v != "0")
            && std::fs::read(&self.path).is_ok_and(|b| has_raw_io(&b))
    }

    fn version(&self) -> String {
        read_string(|b, n| unsafe { (self.get_version_string)(b, n) })
    }

    /// Turn a UHD return code into an error with UHD's own message.
    fn check(&self, what: &str, rc: Err, usrp: Option<Usrp>) -> anyhow::Result<()> {
        if rc == 0 {
            return Ok(());
        }
        let mut msg = match usrp {
            Some(u) if !u.is_null() => {
                read_string(|b, n| unsafe { (self.usrp_last_error)(u, b, n) })
            }
            _ => String::new(),
        };
        if msg.is_empty() {
            msg = read_string(|b, n| unsafe { (self.get_last_error)(b, n) });
        }
        if msg.is_empty() {
            msg = format!("error {rc}");
        }
        Err(anyhow!("{what} failed: {msg}"))
    }
}

/// Silence UHD's console output: start-up messages and the "O"/"D"
/// overflow markers. Must be called before the library is loaded and before
/// other threads start.
///
/// UHD reads its settings with the C runtime's `getenv`. On Windows that
/// sees a copy of the environment made at start-up, which `set_var` does not
/// update, so the variables are also set through `_putenv_s`.
pub fn quiet_logging() {
    for (var, value) in [
        ("UHD_LOG_CONSOLE_LEVEL", "error"),
        ("UHD_LOG_FASTPATH_DISABLE", "1"),
    ] {
        if std::env::var_os(var).is_some() {
            continue;
        }
        // SAFETY: documented precondition: no other thread is running.
        unsafe { std::env::set_var(var, value) };
        #[cfg(windows)]
        {
            unsafe extern "C" {
                fn _putenv_s(name: *const c_char, value: *const c_char) -> c_int;
            }
            if let (Ok(n), Ok(v)) = (CString::new(var), CString::new(value)) {
                // SAFETY: valid NUL-terminated strings; single-threaded.
                unsafe { _putenv_s(n.as_ptr(), v.as_ptr()) };
            }
        }
    }
}

/// Enumerate USRPs. Returns (library path, UHD version, device address
/// strings such as `type=b200,name=...,serial=...,product=B210`).
pub fn list_devices(
    lib: Option<&Path>,
    args: &str,
) -> anyhow::Result<(String, String, Vec<String>)> {
    let api = Api::load(lib)?;
    let cargs = CString::new(args)?;
    let mut out = Vec::new();
    unsafe {
        let mut sv: StringVector = std::ptr::null_mut();
        api.check(
            "uhd_string_vector_make",
            (api.string_vector_make)(&mut sv),
            None,
        )?;
        let r = api.check(
            "uhd_usrp_find",
            (api.usrp_find)(cargs.as_ptr(), &mut sv),
            None,
        );
        if r.is_ok() {
            let mut n = 0usize;
            (api.string_vector_size)(sv, &mut n);
            for i in 0..n {
                out.push(read_string(|b, len| (api.string_vector_at)(sv, i, b, len)));
            }
        }
        (api.string_vector_free)(&mut sv);
        r?;
    }
    Ok((api.path.clone(), api.version(), out))
}

#[derive(Clone, Debug)]
pub struct UhdConfig {
    /// UHD device address, e.g. "type=b200" or "serial=31B92DD".
    pub args: String,
    pub library: Option<PathBuf>,
    pub center_hz: u64,
    pub sample_rate: f64,
    /// Overall RX gain in dB (0-76 on a B210).
    pub gain: f64,
    pub antenna: String,
    /// RX channel (0 = A, 1 = B on a B210).
    pub channel: usize,
    /// Analog filter bandwidth in Hz (default: the sample rate).
    pub bandwidth_hz: Option<f64>,
    /// Sample format on the USB link.
    pub otw: OtwFormat,
    /// Print device settings on stderr.
    pub verbose: bool,
    /// Retune through these centre frequencies (the first one replaces
    /// `center_hz`).
    pub sweep: Option<Sweep>,
    /// Measure the clock's frequency error against a 1 PPS signal on the
    /// time input (see `PPS_SOURCES`) and correct the tuning.
    pub pps: bool,
}

/// Sample format on the USB link ("over the wire").
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum OtwFormat {
    /// 16-bit up to 24 Msps, 8-bit above; 16-bit at every rate when the UHD
    /// library reads USB with WinUSB RAW_IO
    Auto,
    /// 16-bit I/Q: the converter's full 12-bit resolution, 4 bytes per sample
    Sc16,
    /// 8-bit I/Q: half the USB traffic, 48 dB dynamic range (like a HackRF)
    Sc8,
}

impl OtwFormat {
    /// Highest rate (Msps) at which `Auto` keeps 16-bit samples without
    /// RAW_IO. Above it Windows still loses a few samples per thousand at
    /// 56 Msps with 16 bits, and hardly any with 8.
    pub const AUTO_SC16_MAX_MSPS: f64 = 24.0;

    pub fn resolve(self, sample_rate: f64, raw_io: bool) -> &'static str {
        match self {
            OtwFormat::Sc16 => "sc16",
            OtwFormat::Sc8 => "sc8",
            OtwFormat::Auto if raw_io || sample_rate <= Self::AUTO_SC16_MAX_MSPS * 1e6 => "sc16",
            OtwFormat::Auto => "sc8",
        }
    }
}

/// Samples per receive call (and per block handed to the DSP thread).
const RECV_SAMPLES: usize = 131_072;
/// Margin after the retune command returned, for the synthesizer to settle.
const RETUNE_SETTLE_S: f64 = 1e-3;
/// Receive frames UHD queues in the host. The B200 default (16 frames,
/// about 1.6 ms at 20 Msps) overflows whenever the receive thread is
/// descheduled for a moment.
const DEFAULT_RECV_FRAMES: &str = "num_recv_frames=512";
/// Above this rate the largest USB frame is requested: a Windows host is
/// limited by the number of USB transfers per second, not by their size.
const BIG_FRAME_ABOVE: f64 = 20e6;
const BIG_FRAME: &str = "recv_frame_size=16360";
/// Samples per packet for `sc8` in big frames. UHD would use 4092, which
/// overflows the B210's packet FIFO at full rate; 4090 does not.
const BIG_FRAME_SC8_ARGS: &str = "spp=4090";
/// Samples per packet for `sc16` in big frames on Windows without RAW_IO.
/// WinUSB then does about 20,000 reads per second, and a packet that fills
/// the frame costs two. 3834 samples (15352 bytes) end within the first
/// 15360 bytes and cost one.
const ONE_READ_SC16_ARGS: &str = "spp=3834";

/// Device address with the USB buffer settings the sample rate needs, unless
/// the user set them.
fn usb_args(args: &str, fs: f64) -> String {
    let mut v: Vec<&str> = Vec::new();
    if !args.trim().is_empty() {
        v.push(args);
    }
    if !args.contains("num_recv_frames") {
        v.push(DEFAULT_RECV_FRAMES);
    }
    if fs > BIG_FRAME_ABOVE && !args.contains("recv_frame_size") {
        v.push(BIG_FRAME);
    }
    v.join(",")
}

/// Stream arguments: `spp` only in big frames (it would exceed a smaller
/// one). `slow_reads`: Windows without RAW_IO.
fn stream_args(device_args: &str, otw: &str, slow_reads: bool) -> &'static str {
    match otw {
        _ if !device_args.contains(BIG_FRAME) => "",
        "sc8" => BIG_FRAME_SC8_ARGS,
        "sc16" if slow_reads => ONE_READ_SC16_ARGS,
        _ => "",
    }
}

/// Does this UHD library enable WinUSB's RAW_IO mode? Such a build imports
/// the libusb (1.0.30+) function by name; released UHD versions up to 4.11
/// do not. Without it WinUSB passes on one read at a time.
fn has_raw_io(library: &[u8]) -> bool {
    let name = b"libusb_endpoint_set_raw_io";
    library.windows(name.len()).any(|w| w == name)
}

pub struct UhdSource {
    cfg: UhdConfig,
}

impl UhdSource {
    pub fn new(cfg: UhdConfig) -> Self {
        Self { cfg }
    }
}

/// A retune whose marker is still to be placed in the sample stream.
struct PendingRetune {
    /// Stream index of the first sample that may be affected.
    at: u64,
    center_mhz: u32,
    settle: u64,
}

impl PendingRetune {
    /// Where the marker goes in a buffer of `len` samples starting at stream
    /// index `start`: (samples before the marker, settling samples after it),
    /// or `None` when the retune lies beyond the buffer. If a gap swallowed
    /// the retune point, the marker goes at the start of the buffer; settling
    /// ends at `at + settle` either way.
    fn split(&self, start: u64, len: usize) -> Option<(usize, u64)> {
        if self.at >= start + len as u64 {
            return None;
        }
        let cut = self.at.saturating_sub(start);
        Some((
            cut as usize,
            (self.at + self.settle).saturating_sub(start + cut),
        ))
    }
}

/// Device time as (whole seconds, fraction).
type DevTime = (i64, f64);

/// How often the receive loop reads the device time of the last PPS pulse.
const PPS_POLL: Duration = Duration::from_millis(200);
/// Pulses (seconds) over which the clock error is averaged. Long enough to
/// average the pulse jitter (tens of ns) far below 0.01 ppm, short enough
/// to follow the oscillator warming up.
const PPS_WINDOW_S: u64 = 30;
/// Largest clock error taken as real. A pulse interval further from a whole
/// number of seconds is a glitch (or the device time was set) and restarts
/// the measurement.
const PPS_MAX_ERROR_PPM: f64 = 100.0;
/// Change of the estimate (ppm) that updates the correction: 0.02 ppm is
/// about 50 Hz at 2.44 GHz.
const PPS_UPDATE_PPM: f64 = 0.02;
/// Time sources that may carry the PPS: `external` is the PPS connector of a
/// B2x0. Some FPGA images for B210 clones put the on-board GPS module's PPS
/// on `gpsdo` only, others merge both into either.
const PPS_SOURCES: [&str; 2] = ["external", "gpsdo"];
/// No regular pulse for this long: the PPS is missing or was lost.
const PPS_TIMEOUT: Duration = Duration::from_secs(3);

/// Frequency error of the device clock, measured from the device times
/// latched at the pulses of a 1 PPS reference.
///
/// The device time counts master clock ticks. Between two pulses one true
/// second apart it advances by 1 + e seconds, where e is the relative error
/// of the reference oscillator. The local oscillator is synthesized from
/// the same reference, so it is off by the same e: a request for f / (1 + e)
/// tunes to f.
#[derive(Default)]
struct PpsClock {
    /// (whole seconds since the window's first pulse, device time in s) of
    /// the pulses in the window, oldest first.
    pulses: VecDeque<(u64, f64)>,
    /// The last reading, to tell a new pulse from the same one read again.
    last: Option<DevTime>,
}

impl PpsClock {
    /// Feed a reading of the last pulse's device time. Returns true for a
    /// new pulse. The first reading only primes the tracker: it may hold a
    /// pulse latched before the device time was set.
    fn observe(&mut self, t: DevTime) -> bool {
        if self.last == Some(t) {
            return false;
        }
        let primed = self.last.is_some();
        self.last = Some(t);
        if !primed {
            return false;
        }
        let s = t.0 as f64 + t.1;
        let next = match self.pulses.back() {
            None => Some(0),
            Some(&(k, prev)) => {
                // whole seconds since the previous pulse (more than one if
                // pulses were missed)
                let d = s - prev;
                let n = d.round();
                (n >= 1.0 && (d - n).abs() <= PPS_MAX_ERROR_PPM * 1e-6 * n).then(|| k + n as u64)
            }
        };
        match next {
            Some(k) => self.pulses.push_back((k, s)),
            None => {
                self.pulses.clear();
                self.pulses.push_back((0, s));
            }
        }
        while let (Some(&(k0, _)), Some(&(k1, _))) = (self.pulses.front(), self.pulses.back()) {
            if k1 - k0 <= PPS_WINDOW_S {
                break;
            }
            self.pulses.pop_front();
        }
        true
    }

    /// Clock error in ppm (positive: the device clock runs fast) and the
    /// number of seconds it was measured over.
    fn error_ppm(&self) -> Option<(f64, u64)> {
        let (&(k0, t0), &(k1, t1)) = (self.pulses.front()?, self.pulses.back()?);
        let n = k1 - k0;
        (n > 0).then(|| (((t1 - t0) / n as f64 - 1.0) * 1e6, n))
    }
}

/// The frequency to request from a radio whose clock runs `ppm` fast, so
/// that it actually tunes to `hz`.
fn corrected_freq(hz: f64, ppm: f64) -> f64 {
    hz / (1.0 + ppm * 1e-6)
}

/// Stream index of the sample taken at device time `t`, sample 0 being at
/// `t0`. Whole seconds and fractions are subtracted separately so that no
/// precision is lost after hours of streaming.
fn sample_index(fs: f64, t0: DevTime, t: DevTime) -> u64 {
    let d = (t.0 - t0.0) as f64 * fs + (t.1 - t0.1) * fs;
    d.round().max(0.0) as u64
}

/// Hands blocks to the DSP thread, keeping the stream's time base: samples
/// that cannot be queued are announced later as a gap.
struct Feeder {
    tx: Sender<IqBlock>,
    pending_gap: u64,
    dropped: u64,
}

impl Feeder {
    /// Returns false when the receiver is gone.
    fn send(&mut self, block: IqBlock) -> bool {
        let n = block.num_samples();
        if self.pending_gap > 0 {
            match self.tx.try_send(IqBlock::Gap(self.pending_gap)) {
                Ok(()) => self.pending_gap = 0,
                Err(TrySendError::Full(_)) => {
                    self.pending_gap += n;
                    self.dropped += n;
                    return true;
                }
                Err(TrySendError::Disconnected(_)) => return false,
            }
        }
        match self.tx.try_send(block) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => {
                self.pending_gap += n;
                self.dropped += n;
                true
            }
            Err(TrySendError::Disconnected(_)) => false,
        }
    }

    /// A marker must not be dropped: wait for room.
    fn send_marker(&mut self, block: IqBlock) -> bool {
        if self.pending_gap > 0 {
            if self.tx.send(IqBlock::Gap(self.pending_gap)).is_err() {
                return false;
            }
            self.pending_gap = 0;
        }
        self.tx.send(block).is_ok()
    }
}

impl IqSource for UhdSource {
    fn run(
        self: Box<Self>,
        tx: Sender<IqBlock>,
        stop: Arc<AtomicBool>,
    ) -> anyhow::Result<SourceStats> {
        let c = &self.cfg;
        let api = Api::load(c.library.as_deref())?;
        let args = usb_args(&c.args, c.sample_rate);
        let cargs = CString::new(args.as_str())?;
        let mut usrp: Usrp = std::ptr::null_mut();
        unsafe {
            if let Err(e) = api.check(
                "uhd_usrp_make",
                (api.usrp_make)(&mut usrp, cargs.as_ptr()),
                None,
            ) {
                if !usrp.is_null() {
                    (api.usrp_free)(&mut usrp);
                }
                return Err(e).context(
                    "is the USRP connected and not used by another program? \
                     (`uhd_find_devices` lists what UHD sees)",
                );
            }
        }
        let mut rx: RxStreamer = std::ptr::null_mut();
        let mut md: RxMetadata = std::ptr::null_mut();
        let result = unsafe { self.stream(&api, usrp, &mut rx, &mut md, tx, &stop) };
        unsafe {
            if !rx.is_null() {
                let cmd = StreamCmd {
                    stream_mode: STREAM_MODE_STOP_CONTINUOUS,
                    num_samps: 0,
                    stream_now: true,
                    time_spec_full_secs: 0,
                    time_spec_frac_secs: 0.0,
                };
                (api.rx_streamer_issue_stream_cmd)(rx, &cmd);
                (api.rx_streamer_free)(&mut rx);
            }
            if !md.is_null() {
                (api.rx_metadata_free)(&mut md);
            }
            (api.usrp_free)(&mut usrp);
        }
        stop.store(true, Ordering::Relaxed);
        result
    }
}

impl UhdSource {
    /// Configure the radio and stream until stopped. The caller frees the
    /// handles.
    unsafe fn stream(
        &self,
        api: &Api,
        usrp: Usrp,
        rx: &mut RxStreamer,
        md: &mut RxMetadata,
        tx: Sender<IqBlock>,
        stop: &AtomicBool,
    ) -> anyhow::Result<SourceStats> {
        let c = &self.cfg;
        let ch = c.channel;
        let u = Some(usrp);
        let fs = c.sample_rate;
        let sweep = c.sweep.as_ref().filter(|s| !s.centers_mhz.is_empty());
        let center_hz = sweep.map_or(c.center_hz, |s| s.centers_mhz[0] as u64 * 1_000_000);
        let empty = CString::new("")?;
        let antenna = CString::new(c.antenna.as_str())?;
        unsafe {
            let set_time_source = |name: &str| -> anyhow::Result<()> {
                let cname = CString::new(name)?;
                api.check(
                    "set_time_source",
                    (api.usrp_set_time_source)(usrp, cname.as_ptr(), 0),
                    u,
                )
            };
            if c.pps {
                set_time_source(PPS_SOURCES[0])
                    .context("this USRP has no external PPS input (needed by --pps)")?;
            }
            api.check("set_rx_rate", (api.usrp_set_rx_rate)(usrp, fs, ch), u)?;
            let mut actual = 0.0;
            api.check(
                "get_rx_rate",
                (api.usrp_get_rx_rate)(usrp, ch, &mut actual),
                u,
            )?;
            // The channelizer needs exactly one channel per MHz.
            if (actual - fs).abs() > 1.0 {
                bail!(
                    "the USRP cannot sample at {:.3} Msps (it offers {:.6} Msps)",
                    fs / 1e6,
                    actual / 1e6
                );
            }
            let bw = c.bandwidth_hz.unwrap_or(fs);
            api.check(
                "set_rx_bandwidth",
                (api.usrp_set_rx_bandwidth)(usrp, bw, ch),
                u,
            )?;
            api.check(
                "set_rx_antenna",
                (api.usrp_set_rx_antenna)(usrp, antenna.as_ptr(), ch),
                u,
            )?;
            api.check(
                "set_rx_gain",
                (api.usrp_set_rx_gain)(usrp, c.gain, ch, empty.as_ptr()),
                u,
            )?;
            // `rf_policy` NONE leaves the synthesizer alone and moves only
            // the FPGA's digital mixer: no settling, no gap in the samples.
            let tune = |hz: f64, rf_policy: c_int| -> anyhow::Result<TuneResult> {
                let mut req = TuneRequest {
                    target_freq: hz,
                    rf_freq_policy: rf_policy,
                    rf_freq: 0.0,
                    dsp_freq_policy: TUNE_POLICY_AUTO,
                    dsp_freq: 0.0,
                    args: empty.as_ptr(),
                };
                let mut res = TuneResult::default();
                api.check(
                    "set_rx_freq",
                    (api.usrp_set_rx_freq)(usrp, &mut req, ch, &mut res),
                    u,
                )?;
                Ok(res)
            };
            let tuned = tune(center_hz as f64, TUNE_POLICY_AUTO)?;
            let raw_io = api.raw_io();
            let dev_args = usb_args(&c.args, fs);
            let otw_name = c.otw.resolve(fs, raw_io);
            if c.verbose {
                let mut gain = 0.0;
                (api.usrp_get_rx_gain)(usrp, ch, empty.as_ptr(), &mut gain);
                let mut mcr = 0.0;
                (api.usrp_get_master_clock_rate)(usrp, 0, &mut mcr);
                let name = read_string(|b, n| (api.usrp_get_mboard_name)(usrp, 0, b, n));
                eprintln!(
                    "USRP {name}: {} (UHD {}) | {:.3} MHz (LO {:.3} MHz), {:.1} Msps {otw_name} (master clock {:.2} MHz), \
                     bandwidth {:.1} MHz, gain {:.0} dB, antenna {}, channel {ch}{}{}",
                    api.path,
                    api.version(),
                    center_hz as f64 / 1e6,
                    tuned.actual_rf_freq / 1e6,
                    actual / 1e6,
                    mcr / 1e6,
                    bw / 1e6,
                    gain,
                    c.antenna,
                    if c.pps {
                        ", clock corrected from PPS"
                    } else {
                        ""
                    },
                    if raw_io { ", USB RAW_IO" } else { "" },
                );
            }

            let cpu = CString::new("fc32")?;
            let otw = CString::new(otw_name)?;
            let stream_args =
                CString::new(stream_args(&dev_args, otw_name, cfg!(windows) && !raw_io))?;
            // The receive loop must keep up with the USB transfers; UHD asks
            // the OS for a higher priority (ignored if not permitted).
            if let Some(f) = api.set_thread_priority {
                f(0.5, true);
            }
            let chans = [ch];
            let mut sargs = StreamArgs {
                cpu_format: cpu.as_ptr(),
                otw_format: otw.as_ptr(),
                args: stream_args.as_ptr(),
                channel_list: chans.as_ptr(),
                n_channels: 1,
            };
            api.check("uhd_rx_streamer_make", (api.rx_streamer_make)(rx), u)?;
            api.check(
                "get_rx_stream",
                (api.usrp_get_rx_stream)(usrp, &mut sargs, *rx),
                u,
            )?;
            api.check("uhd_rx_metadata_make", (api.rx_metadata_make)(md), u)?;
            api.check("set_time_now", (api.usrp_set_time_now)(usrp, 0, 0.0, 0), u)?;
            let cmd = StreamCmd {
                stream_mode: STREAM_MODE_START_CONTINUOUS,
                num_samps: 0,
                stream_now: true,
                time_spec_full_secs: 0,
                time_spec_frac_secs: 0.0,
            };
            api.check(
                "start streaming",
                (api.rx_streamer_issue_stream_cmd)(*rx, &cmd),
                u,
            )?;

            let index_of = |t0: DevTime, t: DevTime| sample_index(fs, t0, t);
            let now = || -> anyhow::Result<DevTime> {
                let (mut full, mut frac) = (0i64, 0.0f64);
                api.check(
                    "get_time_now",
                    (api.usrp_get_time_now)(usrp, 0, &mut full, &mut frac),
                    u,
                )?;
                Ok((full, frac))
            };

            let last_pps = || -> anyhow::Result<DevTime> {
                let (mut full, mut frac) = (0i64, 0.0f64);
                api.check(
                    "get_time_last_pps",
                    (api.usrp_get_time_last_pps)(usrp, 0, &mut full, &mut frac),
                    u,
                )?;
                Ok((full, frac))
            };

            let mut feeder = Feeder {
                tx,
                pending_gap: 0,
                dropped: 0,
            };
            // PPS clock correction
            let mut pps = c.pps.then(PpsClock::default);
            let mut applied_ppm = 0.0f64;
            let mut corrected = false;
            let mut ppm_range = (f64::INFINITY, f64::NEG_INFINITY);
            let mut nominal_hz = center_hz as f64;
            let mut last_poll = Instant::now();
            let mut last_pulse = Instant::now();
            let mut pps_missing = false;
            let mut pps_source = 0usize;
            let mut stats = SourceStats::default();
            let mut buf = vec![Complex32::new(0.0, 0.0); RECV_SAMPLES];
            // stream index of the next expected sample, and time of index 0
            let mut next = 0u64;
            let mut t0: Option<DevTime> = None;
            let mut overflows = 0u64;
            let mut timeouts = 0u32;
            let dwell = sweep.map(|s| ((s.dwell * fs) as u64).max(1));
            let mut step = 0usize;
            let mut next_retune = dwell.unwrap_or(u64::MAX);
            let mut pending: Option<PendingRetune> = None;
            let settle_extra = (RETUNE_SETTLE_S * fs) as u64;

            while !stop.load(Ordering::Relaxed) {
                // Retune between receive calls, timed by the device clock.
                if let (Some(sw), Some(dw), Some(t0v), None) = (sweep, dwell, t0, &pending) {
                    if sw.centers_mhz.len() > 1 && next >= next_retune {
                        step = (step + 1) % sw.centers_mhz.len();
                        let f = sw.centers_mhz[step];
                        nominal_hz = f as f64 * 1e6;
                        let before = now()?;
                        tune(corrected_freq(nominal_hz, applied_ppm), TUNE_POLICY_AUTO)?;
                        let after = now()?;
                        let at = index_of(t0v, before);
                        let settle = index_of(t0v, after).saturating_sub(at) + settle_extra;
                        pending = Some(PendingRetune {
                            at,
                            center_mhz: f,
                            settle,
                        });
                        while next_retune <= next {
                            next_retune += dw;
                        }
                    }
                }

                // Follow the clock error and correct the tuning.
                if let Some(clock) = pps.as_mut().filter(|_| last_poll.elapsed() >= PPS_POLL) {
                    last_poll = Instant::now();
                    // only regular pulses count: an open input may pick up noise
                    let pulse = clock.observe(last_pps()?);
                    let estimate = clock.error_ppm().filter(|_| pulse);
                    if let Some((ppm, span)) = estimate {
                        last_pulse = last_poll;
                        if pps_missing && c.verbose {
                            eprintln!("USRP: PPS pulses are back");
                        }
                        pps_missing = false;
                        ppm_range = (ppm_range.0.min(ppm), ppm_range.1.max(ppm));
                        if !corrected || (ppm - applied_ppm).abs() >= PPS_UPDATE_PPM {
                            tune(corrected_freq(nominal_hz, ppm), TUNE_POLICY_NONE)?;
                            if !corrected && c.verbose {
                                eprintln!(
                                    "USRP: clock {ppm:+.3} ppm from PPS on '{}' ({span} s); tuning \
                                         corrected by {:+.2} kHz",
                                    PPS_SOURCES[pps_source],
                                    (corrected_freq(nominal_hz, ppm) - nominal_hz) / 1e3
                                );
                            }
                            applied_ppm = ppm;
                            corrected = true;
                        }
                    } else if last_pulse.elapsed() >= PPS_TIMEOUT && (!corrected || !pps_missing) {
                        // Until the first correction, keep trying the sources in turn.
                        let mut tried_all = true;
                        if !corrected {
                            pps_source = (pps_source + 1) % PPS_SOURCES.len();
                            tried_all = pps_source == 0;
                            // a device without this source keeps the one it has
                            let _ = set_time_source(PPS_SOURCES[pps_source]);
                            *clock = PpsClock::default();
                            last_pulse = last_poll;
                        }
                        let report = tried_all && !pps_missing;
                        pps_missing |= tried_all;
                        if c.verbose && report {
                            if corrected {
                                eprintln!(
                                    "USRP: PPS lost; keeping the last correction \
                                     ({applied_ppm:+.3} ppm)"
                                );
                            } else {
                                eprintln!(
                                    "USRP: no PPS pulses on the time input (is the GPS \
                                     receiver locked?); frequency not corrected yet"
                                );
                            }
                        }
                    }
                }

                let mut got = 0usize;
                let mut ptr = buf.as_mut_ptr() as *mut c_void;
                let rc =
                    (api.rx_streamer_recv)(*rx, &mut ptr, RECV_SAMPLES, md, 1.0, false, &mut got);
                api.check("recv", rc, u)?;
                let mut code = 0;
                (api.rx_metadata_error_code)(*md, &mut code);
                match code {
                    RX_ERROR_NONE => timeouts = 0,
                    RX_ERROR_OVERFLOW => {
                        // the next buffer's time stamp shows how much was lost
                        overflows += 1;
                        continue;
                    }
                    RX_ERROR_TIMEOUT => {
                        timeouts += 1;
                        if timeouts >= 5 {
                            bail!("the USRP stopped streaming (device disconnected?)");
                        }
                        continue;
                    }
                    other => bail!("USRP receive error (metadata code 0x{other:x})"),
                }
                if got == 0 {
                    continue;
                }
                let mut has_time = false;
                (api.rx_metadata_has_time_spec)(*md, &mut has_time);
                let mut index = next;
                if has_time {
                    let (mut full, mut frac) = (0i64, 0.0f64);
                    (api.rx_metadata_time_spec)(*md, &mut full, &mut frac);
                    match t0 {
                        None => t0 = Some((full, frac)),
                        Some(t0v) => index = index_of(t0v, (full, frac)),
                    }
                }
                if index > next {
                    // samples lost in the device or the host (overflow)
                    let lost = index - next;
                    stats.dropped += lost;
                    if !feeder.send_marker(IqBlock::Gap(lost)) {
                        break;
                    }
                }
                let start = index.max(next);
                let skip = (start - index) as usize;
                if skip >= got {
                    continue;
                }
                let mut data = &buf[skip..got];
                let mut at = start;
                // place a pending retune marker at its exact sample
                if let Some(p) = &pending {
                    if let Some((cut, settle)) = p.split(at, data.len()) {
                        if cut > 0 && !feeder.send(IqBlock::Cf32(data[..cut].to_vec())) {
                            break;
                        }
                        let marker = IqBlock::Retune {
                            center_mhz: p.center_mhz,
                            settle,
                        };
                        if !feeder.send_marker(marker) {
                            break;
                        }
                        data = &data[cut..];
                        at += cut as u64;
                        pending = None;
                    }
                }
                if !data.is_empty() && !feeder.send(IqBlock::Cf32(data.to_vec())) {
                    break;
                }
                next = at + data.len() as u64;
                stats.samples = next;
            }
            stats.dropped += feeder.dropped;
            if corrected && c.verbose {
                eprintln!(
                    "USRP: clock {applied_ppm:+.3} ppm from PPS ({:+.3} to {:+.3} ppm during the capture)",
                    ppm_range.0, ppm_range.1
                );
            }
            if overflows > 0 && c.verbose {
                eprintln!(
                    "USRP: {overflows} overflow(s); the lost samples are accounted for as gaps"
                );
            }
            Ok(stats)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retune_marker_placement() {
        let p = PendingRetune {
            at: 1200,
            center_mhz: 2427,
            settle: 300,
        };
        // inside the buffer: 200 samples before the marker
        assert_eq!(p.split(1000, 500), Some((200, 300)));
        // at the very first sample
        assert_eq!(p.split(1200, 10), Some((0, 300)));
        // beyond the buffer
        assert_eq!(p.split(1000, 200), None);
        assert_eq!(p.split(1000, 201), Some((200, 300)));
        // a gap swallowed the retune point: marker at the start, the rest
        // of the settling time still applies
        assert_eq!(p.split(1350, 100), Some((0, 150)));
        // ... or all of it already passed
        assert_eq!(p.split(1600, 100), Some((0, 0)));
    }

    #[test]
    fn sample_index_from_device_time() {
        let fs = 20e6;
        assert_eq!(sample_index(fs, (5, 0.25), (5, 0.25)), 0);
        assert_eq!(sample_index(fs, (5, 0.25), (6, 0.25 + 0.5e-6)), 20_000_010);
        // the fraction wraps across a whole second
        assert_eq!(sample_index(fs, (5, 0.9), (6, 0.1)), 4_000_000);
        // after ten hours, still exact to the sample
        assert_eq!(
            sample_index(fs, (0, 0.0), (36_000, 0.05e-6)),
            720_000_000_001
        );
        // never negative
        assert_eq!(sample_index(fs, (5, 0.5), (5, 0.4)), 0);
    }

    /// Device times of pulses from a clock `ppm` fast, starting at `start`
    /// (s), with alternating jitter of `jitter` s.
    fn pulses(start: f64, ppm: f64, n: usize, jitter: f64) -> Vec<DevTime> {
        (0..n)
            .map(|i| {
                let j = if i % 2 == 0 { jitter } else { -jitter };
                let t = start + i as f64 * (1.0 + ppm * 1e-6) + j;
                (t.floor() as i64, t - t.floor())
            })
            .collect()
    }

    #[test]
    fn pps_clock_error() {
        let mut c = PpsClock::default();
        let p = pulses(0.37, 2.5, 40, 30e-9);
        // the first reading only primes; the same pulse read twice counts once
        assert!(!c.observe(p[0]));
        assert!(c.observe(p[1]));
        assert!(!c.observe(p[1]));
        assert_eq!(c.error_ppm(), None);
        assert!(c.observe(p[2]));
        let (e, span) = c.error_ppm().unwrap();
        assert_eq!(span, 1);
        assert!((e - 2.5).abs() < 0.07, "{e}");
        for &t in &p[3..] {
            c.observe(t);
        }
        // the window holds PPS_WINDOW_S seconds; the jitter averages out
        let (e, span) = c.error_ppm().unwrap();
        assert_eq!(span, PPS_WINDOW_S);
        assert!((e - 2.5).abs() < 0.003, "{e}");
    }

    #[test]
    fn pps_missed_pulses_and_glitches() {
        let mut c = PpsClock::default();
        let p = pulses(10.0, -4.0, 12, 0.0);
        c.observe((0, 0.5)); // stale latch from before the time was set
        c.observe(p[0]);
        c.observe(p[1]);
        // pulses 2-4 missed (GPS dropout): still whole seconds apart
        c.observe(p[5]);
        let (e, span) = c.error_ppm().unwrap();
        assert_eq!(span, 5);
        assert!((e + 4.0).abs() < 1e-6, "{e}");
        // a spurious pulse restarts the measurement ...
        c.observe((p[5].0, p[5].1 + 0.3));
        assert_eq!(c.error_ppm(), None);
        // ... which then continues from it
        c.observe((p[6].0, p[6].1 + 0.3));
        let (e, span) = c.error_ppm().unwrap();
        assert_eq!(span, 1);
        assert!((e + 4.0).abs() < 1e-6, "{e}");
        // a time step (device time set) also restarts it
        c.observe((3, 0.25));
        assert_eq!(c.error_ppm(), None);
    }

    #[test]
    fn frequency_correction() {
        // a clock 2 ppm fast tunes 2 ppm high: ask for less
        let f = 2_441e6;
        let req = corrected_freq(f, 2.0);
        assert!((req * (1.0 + 2e-6) - f).abs() < 1e-3);
        assert!((f - req - 4882.0).abs() < 1.0);
        assert_eq!(corrected_freq(f, 0.0), f);
    }

    #[test]
    fn otw_format_choice() {
        assert_eq!(OtwFormat::Auto.resolve(20e6, false), "sc16");
        assert_eq!(OtwFormat::Auto.resolve(24e6, false), "sc16");
        assert_eq!(OtwFormat::Auto.resolve(40e6, false), "sc8");
        assert_eq!(OtwFormat::Auto.resolve(56e6, true), "sc16");
        assert_eq!(OtwFormat::Sc16.resolve(56e6, false), "sc16");
        assert_eq!(OtwFormat::Sc8.resolve(8e6, true), "sc8");
    }

    #[test]
    fn usb_buffer_settings() {
        assert_eq!(usb_args("", 20e6), "num_recv_frames=512");
        assert_eq!(
            usb_args("type=b200", 40e6),
            "type=b200,num_recv_frames=512,recv_frame_size=16360"
        );
        let user = "num_recv_frames=64,recv_frame_size=8176";
        assert_eq!(usb_args(user, 40e6), user);
        let big = usb_args("", 40e6);
        assert_eq!(stream_args(&big, "sc8", true), "spp=4090");
        assert_eq!(stream_args(&big, "sc8", false), "spp=4090");
        assert_eq!(stream_args(&big, "sc16", true), "spp=3834");
        assert_eq!(stream_args(&big, "sc16", false), "");
        assert_eq!(stream_args(&usb_args("", 20e6), "sc8", true), "");
        assert_eq!(stream_args(user, "sc8", true), "");
        assert_eq!(stream_args(user, "sc16", true), "");
    }

    #[test]
    fn raw_io_detection() {
        assert!(has_raw_io(b"\0libusb_open\0libusb_endpoint_set_raw_io\0"));
        assert!(!has_raw_io(b"\0libusb_open\0libusb_submit_transfer\0"));
        assert!(!has_raw_io(b""));
    }

    #[test]
    fn library_candidates() {
        let v = candidate_paths(Some(Path::new("custom/uhd.dll")));
        assert_eq!(v, vec![PathBuf::from("custom/uhd.dll")]);
        let v = candidate_paths(None);
        assert!(!v.is_empty());
        if cfg!(windows) {
            // the Ettus installer comes before PothosSDR's older copy
            let pos = |s: &str| v.iter().position(|p| p.to_string_lossy().contains(s));
            assert!(pos(r"\UHD\bin").unwrap() < pos("PothosSDR").unwrap());
        }
    }
}
