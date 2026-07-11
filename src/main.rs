#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(core_float_math)]
#![feature(type_alias_impl_trait)]

use crate::dma_double_buf::{
    BUFFER_SIZE, DoubleBuffer, I2S_1_RX_BUFFER, I2S_1_TX_BUFFER, Read, Write,
    enable_double_buffer_irq,
};
use crate::dtmf::{
    DTMF_IIR_CONST, FilterWindow, Goertzel, HIGH_FREQ, HOLD_WINDOWS, IIRFilter, LOW_FREQ,
    RELEASE_WINDOWS, WINDOW_SIZE, band_stats, const_sin, detect_key,
};
use crate::pio_i2s_inout::{PioI2sInOut, PioI2sInOutProgram, PioI2sMClk, PioI2sMClkProgram};
use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_rp::clocks::{ClockConfig, CoreVoltage};
use embassy_rp::config::Config;
use embassy_rp::gpio::{Input, Output};
use embassy_rp::interrupt::InterruptExt;
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, PIO0};
use embassy_rp::pio::{InterruptHandler, Pio};
use embassy_rp::pwm::{Pwm, SetDutyCycle};
use embassy_rp::{bind_interrupts, dma};
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, ThreadModeRawMutex};
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Ticker, Timer};
use micromath::F32Ext as _;
use oggopus_embedded::opus::OpusHeader;
use oggopus_embedded::states::ReaderState;
use static_cell::{StaticCell, make_static};

use {defmt_rtt as _, panic_probe as _};

mod dtmf;
mod pio_i2s_inout;
// mod pio_in;
mod dma_double_buf;

use oggopus_embedded::{BitstreamReader, Packets, prelude::*};
use opus_embedded::prelude::*;

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
});

pub const SAMPLE_RATE: u32 = 48_000;
const BIT_DEPTH: u32 = 32;

use sgtl5000::*;

const I16_MAX_RECIP: f32 = 1.0 / i16::MAX as f32;

static BAD_APPLE: Bitstream<'static> = Bitstream::new(include_bytes!("../bad_apple.opus"));

#[derive(Debug, Default)]
pub enum OutputCommand {
    #[default]
    None,
    DialTone,
    Ringing,
    Busy,
    Reorder,
    Opus(&'static Bitstream<'static>),
    SIT([(u8, bool); 2]),
    FSK(&'static [u8]),
}

struct DTMFDetector<const W: u32> {
    iir: IIRFilter,
    window: FilterWindow<W>,
    low_g: [Goertzel<W>; 4],
    high_g: [Goertzel<W>; 4],
    low: [f32; 4],
    high: [f32; 4],
    candidate: Option<char>,
    active_char: Option<char>,
    hold_count: u32,
    release_count: u32,
    norm: f32,
    sample_i: u32,
    active_message: Option<char>,
}

impl<const W: u32> DTMFDetector<W> {
    pub fn new() -> Self {
        Self {
            iir: IIRFilter::new(DTMF_IIR_CONST),
            window: FilterWindow::<W>::new(0.53836),
            low_g: LOW_FREQ.map(|v| Goertzel::<W>::new(v)),
            high_g: HIGH_FREQ.map(|v| Goertzel::<W>::new(v)),
            low: [0.0f32; 4],
            high: [0.0f32; 4],
            candidate: None,
            hold_count: 0,
            active_char: None,
            release_count: 0,
            norm: 0.0,
            sample_i: 0,
            active_message: None,
        }
    }

    pub fn next(&mut self, sample: f32) {
        let w = self.window.next(self.iir.next(sample));
        self.norm += w * w;

        self.low[0] = self.low_g[0].next(w, self.norm);
        self.low[1] = self.low_g[1].next(w, self.norm);
        self.low[2] = self.low_g[2].next(w, self.norm);
        self.low[3] = self.low_g[3].next(w, self.norm);

        self.high[0] = self.high_g[0].next(w, self.norm);
        self.high[1] = self.high_g[1].next(w, self.norm);
        self.high[2] = self.high_g[2].next(w, self.norm);
        self.high[3] = self.high_g[3].next(w, self.norm);

        if self.sample_i == WINDOW_SIZE - 1 {
            self.sample_i = 0;
            self.norm = 0.0;

            let detected = detect_key(&self.low, &self.high);

            // ── hold: require HOLD_WINDOWS consecutive hits before firing ──
            if detected == self.candidate {
                self.hold_count += 1;
            } else {
                self.candidate = detected;
                self.hold_count = 1;
            }

            // ── release: tolerate brief dropouts before clearing ──────────
            if let Some(active) = self.active_char {
                if detected == Some(active) {
                    self.release_count = 0;
                } else {
                    self.release_count += 1;
                    if self.release_count > RELEASE_WINDOWS {
                        self.active_char = None;
                        self.release_count = 0;
                        self.candidate = None;
                        self.hold_count = 0;
                    }
                }
            }

            // ── fire when hold threshold met and key not already active ───
            if self.hold_count > HOLD_WINDOWS
                && self.candidate.is_some()
                && self.active_char != self.candidate
            {
                self.active_char = self.candidate;
                self.release_count = 0;

                self.active_message = self.active_char;

                let (li, lp, ls) = band_stats(&self.low);
                let (hi, hp, hs) = band_stats(&self.high);
                info!(
                    "KEY: {}   low={} ({}×)   high={} ({}×)",
                    self.active_char.unwrap(),
                    lp,
                    lp / ls,
                    hp,
                    hp / hs,
                );
            }
        } else {
            self.sample_i += 1;
        }
    }

    pub fn take_active_char(&mut self) -> Option<char> {
        self.active_message.take()
    }
}

#[embassy_executor::task(pool_size = 2)]
async fn hook_trigger_task(
    mut hook: Input<'static>,
    signal: &'static Signal<CriticalSectionRawMutex, bool>,
) -> ! {
    loop {
        hook.wait_for_any_edge().await;
        let mut t = Timer::after_millis(10);

        match select(t, hook.wait_for_any_edge()).await {
            embassy_futures::select::Either::First(_) => {
                signal.signal(hook.is_high());
                info!("on_hook: {}", hook.is_high())
            }
            embassy_futures::select::Either::Second(_) => {
                t = Timer::after_millis(10);
            }
        }
    }
}

#[embassy_executor::task(pool_size = 2)]
async fn ring_task(
    ring_signal: &'static Signal<CriticalSectionRawMutex, bool>,
    mut ring_pwm: Pwm<'static>,
    mut ring_mode: Output<'static>,
) -> ! {
    let mut is_ringing = false;
    let mut signal_on = false;
    let mut ring_timer = Timer::after_secs(0);
    loop {
        if is_ringing {
            match select(ring_signal.wait(), &mut ring_timer).await {
                embassy_futures::select::Either::First(v) => {
                    ring_pwm.set_duty_cycle_fully_off().unwrap();
                    ring_timer = Timer::after_secs(0);
                    signal_on = false;
                    is_ringing = v;

                    if !is_ringing {
                        ring_mode.set_low();
                    }
                }
                embassy_futures::select::Either::Second(_) => {
                    if signal_on {
                        // Ring 2 seconds on, 4 seconds off
                        ring_pwm.set_duty_cycle_fully_off().unwrap();
                        signal_on = false;
                        ring_timer = Timer::after_secs(4);
                    } else {
                        ring_pwm.set_duty_cycle_percent(50).unwrap();
                        signal_on = true;
                        ring_timer = Timer::after_secs(2);
                    }
                }
            }
        } else {
            is_ringing = ring_signal.wait().await;

            if is_ringing {
                ring_mode.set_high();
            }
        }
    }
}

#[embassy_executor::task(pool_size = 2)]
async fn phone_manager_task(
    ring_signal: &'static Signal<CriticalSectionRawMutex, bool>,
    hook_signal: &'static Signal<CriticalSectionRawMutex, bool>,
    output_command: &'static Signal<ThreadModeRawMutex, OutputCommand>,
) -> ! {
    ring_signal.signal(true);
    output_command.signal(OutputCommand::Ringing);
    loop {
        if hook_signal.wait().await {
            ring_signal.signal(false);
            output_command.signal(OutputCommand::DialTone);
        } else {
            output_command.signal(OutputCommand::None);
        }
    }
}

#[embassy_executor::task]
async fn dtmf_decode_task(b: &'static DoubleBuffer<BUFFER_SIZE, Read>) -> ! {
    let mut buffer = b.get_buffer();

    let mut left_dtmf = DTMFDetector::<WINDOW_SIZE>::new();
    let mut right_dtmf = DTMFDetector::<WINDOW_SIZE>::new();

    loop {
        // trigger transfer of front buffer data to the pio fifo
        // but don't await the returned future, yet
        // now await the dma future. once the dma finishes, the next buffer needs to be queued
        // within DMA_DEPTH / SAMPLE_RATE = 8 / 48000 seconds = 166us

        for (idx, sample) in buffer.iter().enumerate() {
            let v = (((*sample).cast_signed() >> 16) as f32) * I16_MAX_RECIP;

            if idx % 2 == 0 {
                left_dtmf.next(v);

                if let Some(c) = left_dtmf.take_active_char() {
                    info!("left KEY: {}", c);
                }
            } else {
                right_dtmf.next(v);

                if let Some(c) = right_dtmf.take_active_char() {
                    info!("right KEY: {}", c);
                }
            }
        }

        buffer = b.swap().await;
    }
}

#[derive(Debug)]
pub struct OpusPlayer {
    reader: Option<BitstreamReader<'static, 'static, oggopus_embedded::states::InStream>>,
    decoder: Option<Decoder>,
    pcm_i16: [i16; 1920],
    bytes_remaining: usize,
    pointer: usize,
    ended: bool,
    packets: Option<Packets<'static, 1024>>,
}

impl OpusPlayer {
    pub fn load(&mut self, file: &'static Bitstream<'static>) {
        let (reader, header) = match file.reader().read_header() {
            Ok(v) => v,
            Err(_) => panic!("failed to read ogg/opus header"),
        };

        let Either::Continued(reader) = reader else {
            panic!("stream ended after header/comments");
        };

        let channels = match header.channels {
            ChannelMapping::Family0 { channels } => channels,
            _ => panic!("unsupported channel mapping"),
        };

        info!("pre_skip={}", header.pre_skip);
        info!("stream channels={}", channels);

        // Decode to stereo so the output layout is predictable.
        self.decoder = match Decoder::new(SamplingRate::F48k, Channels::Mono) {
            Ok(d) => Some(d),
            Err(_) => panic!("failed to create decoder"),
        };

        self.reader = Some(reader);
        self.bytes_remaining = 0;
        self.pointer = 0;
        self.ended = false;
        self.packets = None;
    }

    pub fn next(&mut self) -> Option<i32> {
        loop {
            if self.ended && self.packets.is_none() {
                return None;
            }

            if self.bytes_remaining == 0 {
                if let Some(p) = self.packets.as_mut() {
                    if let Some(packet) = p.next() {
                        let samples = match self
                            .decoder
                            .as_mut()
                            .unwrap()
                            .decode(packet.data, &mut self.pcm_i16)
                        {
                            Ok(output) => output,
                            Err(_) => panic!("decode failed"),
                        };

                        self.bytes_remaining = samples.len();
                        self.pointer = 0;
                        break;
                    } else {
                        self.packets = None;
                        continue;
                    }
                } else {
                    let (new_reader, packets) =
                        match self.reader.as_mut().unwrap().next_packets::<1024>() {
                            Ok(v) => v,
                            Err(_) => panic!("failed to read packets"),
                        };

                    self.packets = Some(packets);

                    match new_reader {
                        Either::Continued(r) => self.reader = Some(r),
                        Either::Ended(r) => {
                            if !r.has_more() {
                                info!("done");
                                self.ended = true;
                            } else {
                                panic!("unexpected chained stream");
                            }
                        }
                    }

                    continue;
                }
            } else {
                break;
            }
        }

        let v = (self.pcm_i16[self.pointer] as i32) << 16;
        self.pointer += 1;
        self.bytes_remaining -= 1;
        Some(v)
    }
}

impl Default for OpusPlayer {
    fn default() -> Self {
        Self {
            reader: None,
            decoder: None,
            pcm_i16: [0; _],
            bytes_remaining: Default::default(),
            pointer: Default::default(),
            ended: Default::default(),
            packets: Default::default(),
        }
    }
}

#[derive(Debug, Default)]
pub struct ToneWriter {
    current_tone: OutputCommand,
    i_low: f32,
    i_high: f32,
    sample_timer: u32,
    state: usize,
    opus_decoder: OpusPlayer,
}

impl ToneWriter {
    pub fn reset(&mut self) {
        self.current_tone = OutputCommand::None;
        self.i_low = 0.0;
        self.i_high = 0.0;
        self.sample_timer = 0;
        self.state = 0;
    }

    pub fn set_state(&mut self, c: OutputCommand) {
        self.reset();
        self.current_tone = c;
        match self.current_tone {
            OutputCommand::Opus(bitstream) => {
                self.opus_decoder.load(bitstream);
            }
            _ => {}
        }
    }

    pub fn get_signal(&mut self) -> u32 {
        const SIN_LUT: [i32; 512] = const {
            let mut v = [0; _];

            let mut i = 0;

            while i < v.len() {
                v[i] = (const_sin((i as f64 / 511.0) * core::f64::consts::TAU)
                    * (i32::MAX >> 1) as f64) as i32;

                i += 1;
            }

            v
        };

        const SIT_SHORT: u32 = (SAMPLE_RATE * 25) / 69;
        const SIT_LONG: u32 = (SAMPLE_RATE * 5) / 19;

        const SIT_TONES: [[f32; 2]; 2] = [
            [913.8 / SAMPLE_RATE as f32, 985.2 / SAMPLE_RATE as f32],
            [1370.6 / SAMPLE_RATE as f32, 1428.5 / SAMPLE_RATE as f32],
        ];

        let sample;

        match self.current_tone {
            OutputCommand::None => {
                sample = 0;
            }
            OutputCommand::DialTone => {
                sample = (SIN_LUT[(self.i_low * 511.0) as usize]
                    + SIN_LUT[(self.i_high * 511.0) as usize])
                    .cast_unsigned();

                self.i_low += 350.0 / SAMPLE_RATE as f32;
                self.i_high += 440.0 / SAMPLE_RATE as f32;
            }
            OutputCommand::Ringing => {
                if self.state == 0 {
                    sample = (SIN_LUT[(self.i_low * 511.0) as usize]
                        + SIN_LUT[(self.i_high * 511.0) as usize])
                        .cast_unsigned();

                    self.i_low += 440.0 / SAMPLE_RATE as f32;
                    self.i_high += 480.0 / SAMPLE_RATE as f32;

                    if self.sample_timer >= SAMPLE_RATE * 2 {
                        self.state = 1;
                        self.sample_timer = 0;
                    }
                } else {
                    sample = 0;

                    if self.sample_timer >= SAMPLE_RATE * 4 {
                        self.state = 0;
                        self.sample_timer = 0;
                        self.i_low = 0.0;
                        self.i_high = 0.0;
                    }
                }

                self.sample_timer += 1;
            }
            OutputCommand::Busy => {
                if self.state == 1 {
                    sample = (SIN_LUT[(self.i_low * 511.0) as usize]
                        + SIN_LUT[(self.i_high * 511.0) as usize])
                        .cast_unsigned();

                    self.i_low += 480.0 / SAMPLE_RATE as f32;
                    self.i_high += 620.0 / SAMPLE_RATE as f32;

                    if self.sample_timer >= SAMPLE_RATE / 2 {
                        self.state = 0;
                        self.sample_timer = 0;
                    }
                } else {
                    sample = 0;

                    if self.sample_timer >= SAMPLE_RATE / 2 {
                        self.state = 1;
                        self.sample_timer = 0;
                        self.i_low = 0.0;
                        self.i_high = 0.0;
                    }
                }

                self.sample_timer += 1;
            }
            OutputCommand::Reorder => {
                if self.state == 1 {
                    sample = (SIN_LUT[(self.i_low * 511.0) as usize]
                        + SIN_LUT[(self.i_high * 511.0) as usize])
                        .cast_unsigned();

                    self.i_low += 480.0 / SAMPLE_RATE as f32;
                    self.i_high += 620.0 / SAMPLE_RATE as f32;

                    if self.sample_timer >= SAMPLE_RATE / 4 {
                        self.state = 0;
                        self.sample_timer = 0;
                    }
                } else {
                    sample = 0;

                    if self.sample_timer >= SAMPLE_RATE / 4 {
                        self.state = 1;
                        self.sample_timer = 0;
                        self.i_low = 0.0;
                        self.i_high = 0.0;
                    }
                }

                self.sample_timer += 1;
            }
            OutputCommand::SIT(v) => {
                let s = self.state % 4;
                if s == 3 {
                    sample = 0;

                    if self.sample_timer >= 2 * SAMPLE_RATE {
                        self.state += 1;
                        self.sample_timer = 0;
                    }
                } else if s == 2 {
                    sample = SIN_LUT[(self.i_low * 511.0) as usize].cast_unsigned();

                    self.i_low += 1776.7 / SAMPLE_RATE as f32;

                    if self.sample_timer >= SIT_LONG {
                        self.i_low = 0.0;
                        self.sample_timer = 0;

                        if self.state == 2 {
                            self.state += 1;
                        } else {
                            self.current_tone = OutputCommand::None;
                            self.state = 0;
                        }
                    }
                } else {
                    let tone = v[s];

                    sample = SIN_LUT[(self.i_low * 511.0) as usize].cast_unsigned();

                    self.i_low += SIT_TONES[s][tone.0 as usize];

                    if self.sample_timer >= if tone.1 { SIT_LONG } else { SIT_SHORT } {
                        self.state += 1;
                        self.sample_timer = 0;
                        self.i_low = 0.0;
                    }
                }

                self.sample_timer += 1;
            }
            OutputCommand::Opus(_) => {
                sample = match self.opus_decoder.next() {
                    Some(v) => v.cast_unsigned(),
                    None => {
                        self.current_tone = OutputCommand::None;
                        0
                    }
                };
            }
            OutputCommand::FSK(data) => {
                self.sample_timer += 1;
                match self.state {
                    0 => {
                        sample = (SIN_LUT[(self.i_low * 511.0) as usize] >> 4).cast_unsigned();

                        self.i_low += if self.i_high < 0.5 {
                            1200.0 / SAMPLE_RATE as f32
                        } else {
                            2200.0 / SAMPLE_RATE as f32
                        };

                        self.i_high += (1200.0 / 2.0) / SAMPLE_RATE as f32;

                        if self.sample_timer >= (SAMPLE_RATE * 250) / 1000 {
                            self.sample_timer = 0;
                            self.state += 1;
                            self.i_high = 0.0;
                            warn!("switch 0");
                        }
                    }
                    1 => {
                        sample = (SIN_LUT[(self.i_low * 511.0) as usize] >> 4).cast_unsigned();
                        self.i_low += 1200.0 / SAMPLE_RATE as f32;

                        if self.sample_timer >= (SAMPLE_RATE * 150) / 1000 {
                            self.sample_timer = 0;
                            self.state += 1;
                            warn!("switch 1");
                        }
                    }
                    _ => {
                        sample = (SIN_LUT[(self.i_low * 511.0) as usize] >> 4).cast_unsigned();

                        let byte = (self.state - 2) / 10;
                        let offset = (self.state - 2) % 10;
                        let bit = if offset == 0 {
                            false
                        } else if offset == 9 {
                            true
                        } else {
                            ((data[byte] >> offset - 1) & 1) == 1
                        };

                        self.i_low += if bit {
                            1200.0 / SAMPLE_RATE as f32
                        } else {
                            2200.0 / SAMPLE_RATE as f32
                        };

                        if self.sample_timer >= SAMPLE_RATE / 1200 {
                            self.sample_timer = 0;
                            self.state += 1;

                            if self.state >= (data.len() * 10) as usize + 2 {
                                self.state = 0;
                                self.i_low = 0.0;
                                self.current_tone = OutputCommand::None;
                            }
                        }
                    }
                }
            }
        }

        if self.i_low >= 1.0 {
            self.i_low -= 1.0;
        }

        if self.i_high >= 1.0 {
            self.i_high -= 1.0;
        }

        sample
    }
}

#[embassy_executor::task]
async fn tone_write_task(
    b: &'static DoubleBuffer<BUFFER_SIZE, Write>,
    left_output_command: &'static Signal<ThreadModeRawMutex, OutputCommand>,
    right_output_command: &'static Signal<ThreadModeRawMutex, OutputCommand>,
) -> ! {
    let mut buffer = b.get_buffer();

    let mut left_tone = ToneWriter::default();
    let mut right_tone = ToneWriter::default();

    loop {
        if let Some(c) = left_output_command.try_take() {
            left_tone.set_state(c);
        }

        if let Some(c) = right_output_command.try_take() {
            right_tone.set_state(c);
        }

        // fill back buffer with fresh audio samples before awaiting the dma future
        for (idx, sample) in buffer.iter_mut().enumerate() {
            if idx % 2 == 0 {
                *sample = left_tone.get_signal();
            } else {
                *sample = right_tone.get_signal();
            }
        }

        buffer = b.swap().await;

        // now await the dma future. once the dma finishes, the next buffer needs to be queued
        // within DMA_DEPTH / SAMPLE_RATE = 8 / 48000 seconds = 166us
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // let mut config = Config::new(ClockConfig::system_freq(300_000_000).unwrap());
    //
    // embassy_rp::pac::PWM.inte().modify(|w| w.set_ch4(true));
    // unsafe {
    //     cortex_m::peripheral::NVIC::unmask(interrupt::PWM_IRQ_WRAP);
    // }

    // // since for the rp235x there is no official support for higher clock frequencies, `system_freq()` will not set a voltage for us.
    // // We need to guess the core voltage, that is needed for the higher clock frequency. Going with a small increase from the default 1.1V here, based on
    // // what we know about the RP2040. This is not guaranteed to be correct.
    // config.clocks.core_voltage = CoreVoltage::V1_15;

    // // Initialize the peripherals
    // let mut p = embassy_rp::init(config);

    let p = embassy_rp::init(Default::default());

    enable_double_buffer_irq();

    // Show CPU frequency for verification
    let sys_freq = embassy_rp::clocks::clk_sys_freq();
    info!("System clock frequency: {} MHz", sys_freq / 1_000_000);
    // Show core voltage for verification
    let core_voltage = embassy_rp::clocks::core_voltage().unwrap();
    info!("Core voltage: {}", core_voltage);

    let data_out_pin = p.PIN_10;
    let data_in_pin = p.PIN_11;
    let bit_clock_pin = p.PIN_12;
    let left_right_clock_pin = p.PIN_13;
    let m_clock_pin = p.PIN_14;

    // // Setup pio state machine for i2s input
    let Pio {
        mut common,
        sm0,
        sm1,
        sm2,
        ..
    } = Pio::new(p.PIO0, Irqs);
    let program = PioI2sMClkProgram::new(&mut common);
    let mut mclk = PioI2sMClk::new(&mut common, sm0, m_clock_pin, SAMPLE_RATE, 256, &program);
    mclk.start();

    // loop {
    Timer::after_millis(500).await;
    // }
    info!("set up i2c ");
    let sda = p.PIN_0;
    let scl = p.PIN_1;
    // Default I2C config enables internal pull-up resistors.
    let config = embassy_rp::i2c::Config::default();

    let i2c = embassy_rp::i2c::I2c::new_blocking(p.I2C0, scl, sda, config);
    let mut dac_cp = SGTL5000::new(i2c, 0x0A);
    dac_cp.pre_init().unwrap();
    Timer::after_millis(400).await;
    dac_cp
        .init(
            sgtl5000::SampleRate::Hz48000,
            sgtl5000::I2sDataLength::Bits32,
        )
        .unwrap();

    info!("done");

    let program = PioI2sInOutProgram::new(&mut common);
    let mut i2s1 = PioI2sInOut::new(
        &mut common,
        sm1,
        data_out_pin,
        data_in_pin,
        bit_clock_pin,
        left_right_clock_pin,
        SAMPLE_RATE,
        BIT_DEPTH,
        &program,
    );
    i2s1.start();

    // let mut i2s2 = PioI2sInOut::new(
    //     &mut common,
    //     sm1,
    //     data_out_pin,
    //     data_in_pin,
    //     bit_clock_pin,
    //     left_right_clock_pin,
    //     SAMPLE_RATE,
    //     BIT_DEPTH,
    //     &program,
    // );
    // i2s2.start();

    let left_output_signal = make_static!(Signal::new());
    let right_output_signal = make_static!(Signal::new());

    spawner.spawn(dtmf_decode_task(&I2S_1_RX_BUFFER).unwrap());
    spawner
        .spawn(tone_write_task(&I2S_1_TX_BUFFER, left_output_signal, right_output_signal).unwrap());

    let left_hook_signal = make_static!(Signal::new());
    let right_hook_signal = make_static!(Signal::new());

    let left_on_hook_pin = p.PIN_2;
    let left_on_hook_input = Input::new(left_on_hook_pin, embassy_rp::gpio::Pull::None);
    spawner.spawn(hook_trigger_task(left_on_hook_input, left_hook_signal).unwrap());

    let right_on_hook_pin = p.PIN_5;
    let right_on_hook_input = Input::new(right_on_hook_pin, embassy_rp::gpio::Pull::None);
    spawner.spawn(hook_trigger_task(right_on_hook_input, right_hook_signal).unwrap());

    let left_ring_mode_pin = p.PIN_3;
    let left_switch_tip_ring_pin = p.PIN_4;
    let left_ring_mode_output = Output::new(left_ring_mode_pin, embassy_rp::gpio::Level::Low);

    let right_ring_mode_pin = p.PIN_6;
    let right_switch_tip_ring_pin = p.PIN_7;
    let right_ring_mode_output = Output::new(right_ring_mode_pin, embassy_rp::gpio::Level::Low);

    let desired_freq_hz = 25;
    let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();
    let divider = 250u8;
    let period = (clock_freq_hz / (desired_freq_hz * divider as u32)) as u16 - 1;

    let mut c = embassy_rp::pwm::Config::default();
    c.top = period;
    c.divider = divider.into();

    let mut left_pwm = Pwm::new_output_a(p.PWM_SLICE2, left_switch_tip_ring_pin, c.clone());
    left_pwm.set_duty_cycle_fully_off().unwrap();

    let mut right_pwm = Pwm::new_output_b(p.PWM_SLICE3, right_switch_tip_ring_pin, c.clone());
    right_pwm.set_duty_cycle_fully_off().unwrap();

    let left_ring_signal = make_static!(Signal::new());
    spawner.spawn(ring_task(left_ring_signal, left_pwm, left_ring_mode_output).unwrap());

    let right_ring_signal = make_static!(Signal::new());
    spawner.spawn(ring_task(right_ring_signal, right_pwm, right_ring_mode_output).unwrap());

    // spawner
    //     .spawn(phone_manager_task(left_ring_signal, left_hook_signal, left_output_signal).unwrap());

    // spawner.spawn(
    //     phone_manager_task(right_ring_signal, right_hook_signal, right_output_signal).unwrap(),
    // );

    // Timer::after_secs(1).await;
    // left_output_signal.signal(OutputCommand::Opus(&RAM_RANCH));
    // left_output_signal.signal(OutputCommand::Opus(&RAM_RANCH));

    let caller_id = make_static!([0u8; 64]);

    // 128 21 1 8 48 49 50 54 50 48 50 54 2 9 55 57
    // 54 54 48 50 55 55 55 225

    fn write_ascii(data: &str, caller_id: &mut [u8], cid_cursor: &mut usize) {
        caller_id[*cid_cursor] = data.len() as u8;
        *cid_cursor += 1;
        for v in data.chars() {
            caller_id[*cid_cursor] = v as u8;
            *cid_cursor += 1;
        }
    }

    caller_id[0] = 0x80;
    // caller_id[1] = 21 + 13;

    let mut cid_cursor = 2;
    caller_id[cid_cursor] = 1;
    cid_cursor += 1;

    write_ascii("06051515", caller_id, &mut cid_cursor);

    caller_id[cid_cursor] = 2;
    cid_cursor += 1;
    write_ascii("1234567890", caller_id, &mut cid_cursor);

    caller_id[cid_cursor] = 7;
    cid_cursor += 1;
    write_ascii("Test Call", caller_id, &mut cid_cursor);

    caller_id[1] = (cid_cursor - 2) as u8;
    let mut sum = 0u8;

    for v in caller_id[..cid_cursor].iter() {
        sum = sum.wrapping_add(*v);
    }

    caller_id[cid_cursor] = (!sum).wrapping_add(1);

    info!("checksum: {}", caller_id[cid_cursor]);

    cid_cursor += 1;

    // Timer::after_secs(1).await;

    // right_ring_signal.signal(true);

    // Timer::after_millis(2500).await;

    // loop {
    // right_output_signal.signal(OutputCommand::FSK(&caller_id[..cid_cursor]));
    //     Timer::after_secs(1).await;
    // }

    // loop {
    //     info!("hook: {}", right_hook_signal.wait().await);
    // }

    loop {
        if !right_hook_signal.wait().await {
            Timer::after_secs(1).await;

            right_ring_signal.signal(true);

            Timer::after_millis(2500).await;

            right_output_signal.signal(OutputCommand::FSK(&caller_id[..cid_cursor]));
        } else {
            right_ring_signal.signal(false);
            right_output_signal.signal(OutputCommand::Opus(&BAD_APPLE));
        }
    }

    //     // left_output_signal.signal(OutputCommand::Ringing);
    //     // right_output_signal.signal(OutputCommand::SIT([(0, false), (0, false)]));
    //     // Timer::after_secs(10).await;
    // }
    // loop {
    //     let v = chan.wait().await;
    //     if v.

    //     if on_hook_input.is_high() {
    //         ring_mode_output.set_low();
    //     }
    // }
}

// 30 0x55 followed by 20 0xFF

// static TEST_FSK: &'static [u8] = &[
//     0x04, 0x12, 0x30, 0x39, 0x33, 0x30, 0x31, 0x32, 0x32, 0x34, 0x36, 0x30, 0x39, 0x35, 0x35, 0x35,
//     0x31, 0x32, 0x31, 0x32, 0x51,
// ];
//
//
static TEST_FSK: &'static [u8] = &[
    0x80, 0x21, 0x01, 0x08, 0x30, 0x35, 0x32, 0x35, 0x31, 0x32, 0x30, 0x30, 0x02, 0x0C, 0x35, 0x35,
    0x35, 0x2D, 0x35, 0x35, 0x35, 0x2D, 0x35, 0x35, 0x35, 0x35, 0x07, 0x07, 0x54, 0x65, 0x73, 0x74,
    0x69, 0x6E, 0x67, 0x47,
];
