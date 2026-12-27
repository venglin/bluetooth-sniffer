# Changelog

## 0.1.0 (unreleased)

First release.

- HackRF One live capture (libhackrf loaded at run time) and IQ file input
  (`ci8`, `cu8`, `ci16`, `cf32`).
- Polyphase filter-bank channelizer for up to 19 simultaneous 1 MHz channels,
  with wideband (Wi-Fi) rejection.
- Bluetooth LE 1M:
  - advertising decoding;
  - following connections announced by `CONNECT_IND`;
  - promiscuous discovery of existing connections (CRCInit recovery);
  - direction inference.
- Bluetooth BR:
  - LAP extraction with sync word error correction;
  - inquiry and page ID packets;
  - per-piconet UAP and clock discovery;
  - header de-whitening and HEC check;
  - FHS and DM/DH payload decoding with CRC check.
- PCAPNG (LE + BR/EDR) and PCAP output for Wireshark, including live
  streaming to stdout.
- `synth` command and an end-to-end test suite built on synthetic signals.
- Wireshark extcap integration: `btsdr extcap install` registers three
  capture interfaces (LE + BR/EDR, LE only, BR only) with a settings dialog.
- Sensitivity improvements, measured with the new `examples/benchmark.rs`.
  At 50% decoding they gain about 2.5 dB for LE advertising and about 3 dB
  for BR headers:
  - narrower channel filter (±0.6 MHz);
  - soft-decision CRC repair for LE (up to two bit errors);
  - soft majority header decoding and Chase decoding of the rate-2/3 FEC
    for BR;
  - more robust piconet UAP/clock lock (partial-alias aware, POLL slot
    rule).

  `--hard-decisions` restores the previous behaviour for comparison.
- `btsdr synth --impaired` adds realistic radio impairments.
- EDR payload demodulation (π/4-DQPSK and 8DPSK) for 2-DH1 … 3-DH5, with
  CRC check and Wireshark transport/rate flags.
  - The channelizer is widened to ±0.7 MHz for EDR; GFSK keeps a ±0.6 MHz
    filter in its demodulator.
  - GFSK CFO/timing estimation is limited to the start of the burst.
  - `synth` generates EDR packets; `examples/benchmark.rs --edr` measures
    them.
- Live validation with a phone and earbuds:
  - EDR 2-DH1/3-DH1 decoded with valid CRC;
  - LE connections followed and discovered;
  - piconets locked.
- ADC clipping detection: the status line and summary warn and suggest
  lowering the gain.
- BR length plausibility accounts for the transmitter's power ramp-down.
  Idle piconets (only POLL/NULL) of some devices were rejected before;
  locked piconets now de-whiten 95%+ of their headers live.
- The EDR sync threshold was raised to 0.7, so non-standard DPSK packets are
  no longer reported as EDR.
- Band sweep: `btsdr capture --sweep` retunes the HackRF through the whole
  2.4 GHz band, every `--dwell` seconds (default 2).
  - At 20 Msps there are 5 steps of 17 channels.
  - The decoder state and the time base are kept across steps.
  - `--sweep 2410,2427,2472` visits only the given centre frequencies.
  - The extcap settings have a matching option.
  - The status line shows the current centre frequency.
- BR piconet clock recovery: a locked piconet whose clock fails on 5 of its
  last 8 packets is searched for again, with its UAP kept.
  - This happens when a HackRF silently loses samples, e.g. a USB transfer
    (about 10.5 slots). Links that carry only POLL/NULL and encrypted
    payloads stayed undecodable for 2–12 minutes before; live they now
    recover in 0.5–10 s.
  - An FHS is only reported with a valid CRC. Without one it is an
    encrypted DM1 read with the complementary clock (63 − CLK6-1), which
    turns DM1 into FHS and LT_ADDR 1 into 7.
- Drone Remote ID (ASTM F3411-22a, EN 4709-002) in Bluetooth 4 advertising
  (service data UUID 0xFFFA) is decoded without new dependencies.
  - The advertising line shows the Basic ID, Location/Vector, Self-ID,
    System and Operator ID fields, e.g. `rid_id=…`, `rid_pos=…`, `rid_alt=…`,
    `rid_operator_pos=…`; values the drone marks as unknown are left out.
  - The summary names drones by their UAS ID and lists each with its latest
    messages.
  - `synth` has encoders for Remote ID adverts, and an end-to-end test
    decodes them from IQ.
- LE 2M PHY.
  - Bursts on LE channels that decode neither as BR nor as LE 1M are filtered
    again from the buffered wideband input (±1.2 MHz, 4 Msps). They are
    then demodulated at 2 Msym/s. Only the bursts are filtered, which costs
    about 5% of the offline throughput.
  - Connections are followed across `LL_PHY_UPDATE_IND` and discovered
    promiscuously on 2M too. The console shows `BLE2M`, and PCAPNG records
    carry the PHY flag. The summary counts 2M packets per connection.
  - 50% of 27-byte PDUs decode at 12.4 dB SNR per 1 MHz channel, 3 dB above
    LE 1M as the double bit rate implies (`examples/benchmark.rs --le2m`).
  - `synth` has an LE 2M modulator and a 2M connection scenario. Two
    end-to-end tests follow and discover such a connection.
  - Found when a phone connected to a MeshCore companion radio. It switched
    to 2M after 0.2 s, and btsdr lost the connection.
- USRP B200/B210 support (and compatible boards, e.g. B210 clones):
  `btsdr capture -d uhd`.
  - UHD's C API is loaded at run time like libhackrf. The Ettus install
    comes before PothosSDR's older copy.
  - Sample rates up to 56 Msps (53 channels), gain, antenna, RX channel,
    device address and USB sample format (`sc16`, or `sc8` above 24 Msps)
    can be set.
  - Lost samples and sweep retunes are placed exactly from the USRP's time
    stamps. A retune discards 5–6 ms instead of the HackRF's ~35 ms.
  - `btsdr devices` lists USRPs too, and the extcap settings have a
    receiver choice, USRP options and the 40/56 Msps rates. UHD's console
    messages are silenced in extcap mode.
  - Tested live with a B210 clone over USB 3. The test PC sustained about
    100 MB/s: 20 Msps 16-bit and 40 Msps 8-bit work, 56 Msps loses 44% of
    the samples.
- Faster signal processing, for the wider bands:
  - the filter bank and the burst detectors run on several cores (rayon);
  - the polyphase fold uses AVX2/FMA when available, and FFTs are batched;
  - sample conversion and DC removal are parallel and single-pass.

  Offline throughput: 20 Msps from 1.7× to 3.2× real time, 40 Msps 1.9×,
  56 Msps 1.3× (12-core Ryzen). The benchmark results are unchanged.
- LE encryption is recognised. After an `LL_START_ENC_REQ`, payloads are
  shown as encrypted and the connection is marked as encrypted. PHY updates
  and the start of encryption are reported as events. `LL_PHY_REQ`,
  `LL_PHY_RSP` and `LL_PHY_UPDATE_IND` show their PHYs.
  - A connection first seen after its encryption started is recognised by
    three PDUs that cannot be plain text: an L2CAP start fragment with a
    channel ID other than ATT, signalling, SMP or a dynamic channel, or with
    an inconsistent length, or an undefined LL control opcode.
  - Live, in two minutes, three phone connections already on 2M were
    discovered (2413 packets with a valid CRC), and all three were
    recognised as encrypted.
- USRP frequency correction from a 1 PPS signal (`--pps`, and a checkbox in
  the extcap settings).
  - The USRP compares its device clock with the pulses on its PPS input
    (time source `external`, else `gpsdo`; e.g. from a GPS module) to measure the
    reference oscillator's error in ppm.
  - The tuning is corrected. The first estimate comes after two pulses, and
    is then averaged over 30 s.
  - Updates move only the digital mixer, so no samples are lost.
  - Tested on a B210 clone with a built-in GPS module: −0.90 ppm, a
    +2.18 kHz correction at 2.43 GHz. The correction was confirmed by the
    carrier offsets of nearby devices.
- USRP at high sample rates.
  - A UHD library that uses WinUSB's RAW_IO mode is recognised, and `auto`
    then keeps 16-bit samples at every rate. On a B210 clone 56 Msps `sc16`
    ran without loss; without RAW_IO 94% was lost.
  - Above 20 Msps btsdr asks for 16360-byte USB frames, with 4090 samples
    per packet for `sc8`. UHD's `benchmark_rate` ran 61.44 Msps `sc8`
    without loss that way, also with an unmodified UHD 4.11.
  - `--uhd-otw sc16` on Windows without RAW_IO asks for 3834 samples per
    packet, which take one USB read each instead of two: 0.2-0.7% of the
    samples lost at 56 Msps instead of 88%.
