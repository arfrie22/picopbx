use core::{cell::UnsafeCell, marker::PhantomData};

use embassy_rp::pac::PIO0;
use embassy_rp::{dma::Word, interrupt::InterruptExt};
use embassy_rp::{interrupt, pac};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};

use portable_atomic::AtomicBool;

pub enum DoubleBufferMode {
    Read,
    Write,
}

pub trait DoubleBufferModeTrait {
    const MODE: DoubleBufferMode;
}

pub struct Read {}
impl DoubleBufferModeTrait for Read {
    const MODE: DoubleBufferMode = DoubleBufferMode::Read;
}

pub struct Write {}
impl DoubleBufferModeTrait for Write {
    const MODE: DoubleBufferMode = DoubleBufferMode::Write;
}

#[derive(Debug, Clone, Copy)]
struct ChannelWrapper {
    number: u8,
}

impl ChannelWrapper {
    pub const fn build(channel: u8) -> Self {
        Self { number: channel }
    }

    pub fn number(&self) -> u8 {
        self.number
    }

    pub fn regs(&self) -> pac::dma::Channel {
        pac::DMA.ch(self.number() as usize)
    }
}

pub struct DoubleBuffer<const N: usize, MODE: DoubleBufferModeTrait> {
    _phantom: PhantomData<MODE>,
    buf_a: UnsafeCell<[u32; N]>,
    buf_b: UnsafeCell<[u32; N]>,
    pio: pac::pio::Pio,
    state_machine: usize,
    dma_channel: ChannelWrapper,
    signal: Signal<CriticalSectionRawMutex, ()>,
    active_b: AtomicBool,
    waiting_for_swap: AtomicBool,
}

unsafe impl<const N: usize, MODE: DoubleBufferModeTrait> Sync for DoubleBuffer<N, MODE> {}

impl<const N: usize, MODE: DoubleBufferModeTrait> DoubleBuffer<N, MODE> {
    pub const fn new(pio: pac::pio::Pio, sm: usize, channel: u8) -> Self {
        Self {
            _phantom: PhantomData,
            buf_a: UnsafeCell::new([0; N]),
            buf_b: UnsafeCell::new([0; N]),
            pio,
            state_machine: sm,
            dma_channel: ChannelWrapper::build(channel),
            signal: Signal::new(),
            active_b: AtomicBool::new(false),
            waiting_for_swap: AtomicBool::new(false),
        }
    }

    unsafe fn configure(
        &self,
        from: *const u32,
        to: *mut u32,
        len: usize,
        data_size: embassy_rp::pac::dma::vals::DataSize,
        incr_read: bool,
        incr_write: bool,
        dreq: embassy_rp::pac::dma::vals::TreqSel,
        bswap: bool,
    ) {
        let p = self.dma_channel.regs();

        p.read_addr().write_value(from as u32);
        p.write_addr().write_value(to as u32);
        // #[cfg(feature = "rp2040")]
        // p.trans_count().write(|w| {
        //     *w = len as u32;
        // });
        // #[cfg(feature = "_rp235x")]
        p.trans_count().write(|w| {
            w.set_mode(0.into());
            w.set_count(len as u32);
        });

        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);

        p.ctrl_trig().write(|w| {
            w.set_treq_sel(dreq);
            w.set_data_size(data_size);
            w.set_incr_read(incr_read);
            w.set_incr_write(incr_write);
            w.set_irq_quiet(false);
            w.set_chain_to(self.dma_channel.number());
            w.set_bswap(bswap);
            w.set_en(true);
        });

        pac::DMA.inte(0).modify(|w| {
            *w |= 1 << self.dma_channel.number();
        });

        core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    }

    fn start_write(&self) {
        unsafe {
            self.configure(
                if self.active_b.load(core::sync::atomic::Ordering::Relaxed) {
                    self.buf_b.get()
                } else {
                    self.buf_a.get()
                } as *const u32,
                self.pio.txf(self.state_machine).as_ptr() as *mut u32,
                N,
                u32::size(),
                true,
                false,
                pac::dma::vals::TreqSel::from(self.state_machine as u8),
                false,
            );
        }
    }

    fn start_read(&self) {
        unsafe {
            self.configure(
                self.pio.rxf(self.state_machine).as_ptr() as *const u32,
                if self.active_b.load(core::sync::atomic::Ordering::Relaxed) {
                    self.buf_b.get()
                } else {
                    self.buf_a.get()
                } as *mut u32,
                N,
                u32::size(),
                false,
                true,
                pac::dma::vals::TreqSel::from(self.state_machine as u8 + 4),
                false,
            );
        }
    }

    #[inline]
    fn dma_running(&self) -> bool {
        self.dma_channel.regs().ctrl_trig().read().busy()
    }

    pub fn start(&self) {
        if !self.dma_running() {
            match MODE::MODE {
                DoubleBufferMode::Read => self.start_read(),
                DoubleBufferMode::Write => self.start_write(),
            }
        }
    }

    pub fn get_buffer(&self) -> &mut [u32; N] {
        unsafe {
            &mut *if self.active_b.load(core::sync::atomic::Ordering::Relaxed) {
                self.buf_a.get()
            } else {
                self.buf_b.get()
            }
        }
    }

    #[inline]
    fn complete_swap(&self) {
        self.active_b.not(core::sync::atomic::Ordering::Relaxed);
    }

    pub fn finish_dma(&self) {
        if self
            .waiting_for_swap
            .swap(false, core::sync::atomic::Ordering::Relaxed)
        {
            self.complete_swap();
            self.start();
            self.signal.signal(());
        }
    }

    pub async fn swap(&self) -> &mut [u32; N] {
        if self.dma_running() {
            if self
                .waiting_for_swap
                .swap(true, core::sync::atomic::Ordering::Relaxed)
            {
                panic!("Swap should only be called by one thread")
            }

            self.signal.wait().await;
        } else {
            self.complete_swap();
            self.start();
        }

        self.signal.reset();

        self.get_buffer()
    }
}

trait DmaBuffer: Sync {
    fn regs(&self) -> pac::dma::Channel;
    fn channel_number(&self) -> u8;
    fn finish_dma(&self);
}

impl<const N: usize, MODE: DoubleBufferModeTrait> DmaBuffer for DoubleBuffer<N, MODE> {
    fn regs(&self) -> pac::dma::Channel {
        self.dma_channel.regs()
    }
    fn channel_number(&self) -> u8 {
        self.dma_channel.number()
    }
    fn finish_dma(&self) {
        DoubleBuffer::finish_dma(self);
    }
}

pub const BUFFER_SIZE: usize = 960;
pub static I2S_1_RX_BUFFER: DoubleBuffer<BUFFER_SIZE, Read> = DoubleBuffer::new(PIO0, 1, 0);
pub static I2S_1_TX_BUFFER: DoubleBuffer<BUFFER_SIZE, Write> = DoubleBuffer::new(PIO0, 1, 1);
pub static I2S_2_RX_BUFFER: DoubleBuffer<BUFFER_SIZE, Read> = DoubleBuffer::new(PIO0, 2, 2);
pub static I2S_2_TX_BUFFER: DoubleBuffer<BUFFER_SIZE, Write> = DoubleBuffer::new(PIO0, 2, 3);

static BUFFERS: &[&'static dyn DmaBuffer] = &[
    &I2S_1_RX_BUFFER,
    &I2S_1_TX_BUFFER,
    &I2S_2_RX_BUFFER,
    &I2S_2_TX_BUFFER,
];

#[interrupt]
fn DMA_IRQ_1() {
    let ints1 = pac::DMA.ints(1).read();
    for buffer in BUFFERS {
        let channel = buffer.channel_number();

        if ints1 & (1 << channel) != 0 {
            let ctrl_trig = buffer.regs().ctrl_trig().read();
            if ctrl_trig.ahb_error() {
                panic!("DMA: error on DMA_1 channel {}", channel);
            }
            pac::DMA.ints(1).write_value(1 << channel);
            buffer.finish_dma();
        }
    }
}

pub fn enable_double_buffer_irq() {
    unsafe {
        embassy_rp::pac::DMA.inte(1).modify(|v| {
            for buffer in BUFFERS {
                *v |= 1 << buffer.channel_number();
            }
        });

        embassy_rp::interrupt::DMA_IRQ_1.enable();
    }
}
