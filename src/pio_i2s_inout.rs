// Based on https://github.com/earlephilhower/arduino-pico/blob/master/libraries/I2S/src/pio_i2s.pio

use defmt::info;
use embassy_rp::{
    Peri,
    pio::{
        Common, Config, Direction, FifoJoin, Instance, LoadedProgram, PioBatch, PioPin,
        ShiftConfig, ShiftDirection, StateMachine, StateMachineRx, StateMachineTx,
    },
    pio_programs::clock_divider::calculate_pio_clock_divider,
};

pub struct PioI2sMClkProgram<'d, PIO: Instance> {
    prg: LoadedProgram<'d, PIO>,
}

const PIO_I2S_MCLK_PROGRAM_CLK_MULTIPLIER: u32 = 2;

impl<'d, PIO: Instance> PioI2sMClkProgram<'d, PIO> {
    /// Load the program into the given pio
    pub fn new(common: &mut Common<'d, PIO>) -> Self {
        let prg = pio::pio_asm!("set pins, 1", "set pins, 0", "; Loop back to beginning...",);

        let prg = common.load_program(&prg.program);

        Self { prg }
    }
}

/// Pio backed I2S output driver
pub struct PioI2sMClk<'d, P: Instance, const S: usize> {
    sm: StateMachine<'d, P, S>,
}

#[allow(dead_code)]
impl<'d, P: Instance, const S: usize> PioI2sMClk<'d, P, S> {
    /// Configure a state machine to output I2S
    pub fn new(
        common: &mut Common<'d, P>,
        mut sm: StateMachine<'d, P, S>,
        mclk_pin: Peri<'d, impl PioPin>,
        sample_rate: u32,
        clock_multiplier: u32,
        program: &PioI2sMClkProgram<'d, P>,
    ) -> Self {
        let clk_pin = common.make_pio_pin(mclk_pin);

        let bclk_frequency: u32 = sample_rate * clock_multiplier;
        info!(
            "Freq: {}",
            bclk_frequency * PIO_I2S_MCLK_PROGRAM_CLK_MULTIPLIER
        );

        let cfg = {
            let mut cfg = Config::default();
            cfg.use_program(&program.prg, &[]);

            cfg.set_set_pins(&[&clk_pin]);
            cfg.clock_divider =
                calculate_pio_clock_divider(bclk_frequency * PIO_I2S_MCLK_PROGRAM_CLK_MULTIPLIER);
            cfg
        };
        sm.set_config(&cfg);
        sm.set_pin_dirs(Direction::Out, &[&clk_pin]);

        Self { sm }
    }

    /// Start the i2s interface
    pub fn start(&mut self) {
        self.sm.set_enable(true);
    }

    /// Stop the i2s interface
    pub fn stop(&mut self) {
        self.sm.set_enable(false);
    }

    /// Start at the the same as other drivers
    pub fn start_batched(&mut self, b: &mut PioBatch<'d, P>) {
        b.set_enable(&mut self.sm, true);
    }

    /// Stop at the the same as other drivers
    pub fn stop_batched(&mut self, b: &mut PioBatch<'d, P>) {
        b.set_enable(&mut self.sm, false);
    }
}

pub struct PioI2sInOutProgram<'d, PIO: Instance> {
    prg: LoadedProgram<'d, PIO>,
}

const PIO_I2S_INOUT_PROGRAM_CLK_MULTIPLIER: u32 = 4;

impl<'d, PIO: Instance> PioI2sInOutProgram<'d, PIO> {
    /// Load the program into the given pio
    pub fn new(common: &mut Common<'d, PIO>) -> Self {
        let prg = pio::pio_asm!(
            ".side_set 2   ; 0 = bclk, 1=wclk",
            "; The C code should place (number of bits/sample - 2) in Y and",
            "; also update the SHIFTCTRL to be 24 or 32 as appropriate",
            ";                           +----- WCLK",
            ";                           |+---- BCLK",
            "    in pins, 1       side 0b01 ; Adjust for input shift",
            ".wrap_target",
            "    mov x, y         side 0b01",
            "left1:",
            "    out pins, 1      side 0b00 [1]",
            "    in pins, 1       side 0b01",
            "    jmp x--, left1   side 0b01",
            "    out pins, 1      side 0b10 [1] ; Last bit of left has WCLK change per I2S spec",
            "    in pins, 1       side 0b11",
            "    mov x, y         side 0b11",
            "right1:",
            "    out pins, 1      side 0b10 [1]",
            "    in pins, 1       side 0b11",
            "    jmp x--, right1  side 0b11",
            "    out pins, 1      side 0b00 [1]; Last bit of right also has WCLK change",
            "    in pins, 1       side 0b01",
            ".wrap  ; Loop back to beginning...",
        );

        let prg = common.load_program(&prg.program);

        Self { prg }
    }
}

/// Pio backed I2S output driver
pub struct PioI2sInOut<'d, P: Instance, const S: usize> {
    sm: StateMachine<'d, P, S>,
}

#[allow(dead_code)]
impl<'d, P: Instance, const S: usize> PioI2sInOut<'d, P, S> {
    /// Configure a state machine to output I2S
    pub fn new(
        common: &mut Common<'d, P>,
        mut sm: StateMachine<'d, P, S>,
        dout_pin: Peri<'d, impl PioPin>,
        din_pin: Peri<'d, impl PioPin>,
        bit_clock_pin: Peri<'d, impl PioPin>,
        lr_clock_pin: Peri<'d, impl PioPin>,
        sample_rate: u32,
        bit_depth: u32,
        program: &PioI2sInOutProgram<'d, P>,
    ) -> Self {
        let dout_pin = common.make_pio_pin(dout_pin);
        let din_pin = common.make_pio_pin(din_pin);
        let bit_clock_pin = common.make_pio_pin(bit_clock_pin);
        let lr_clock_pin = common.make_pio_pin(lr_clock_pin);

        let bclk_frequency: u32 = sample_rate * bit_depth * 2; // channels

        let cfg = {
            let mut cfg = Config::default();
            cfg.use_program(&program.prg, &[&bit_clock_pin, &lr_clock_pin]);
            cfg.set_out_pins(&[&dout_pin]);
            cfg.set_in_pins(&[&din_pin]);
            cfg.clock_divider =
                calculate_pio_clock_divider(bclk_frequency * PIO_I2S_INOUT_PROGRAM_CLK_MULTIPLIER);

            let bit_count = if bit_depth <= 16 {
                2 * bit_depth
            } else {
                bit_depth
            } as u8;

            cfg.shift_out = ShiftConfig {
                threshold: bit_count,
                direction: ShiftDirection::Left,
                auto_fill: true,
            };

            cfg.shift_in = ShiftConfig {
                threshold: bit_count,
                direction: ShiftDirection::Left,
                auto_fill: true,
            };

            cfg.fifo_join = FifoJoin::Duplex;
            cfg
        };
        sm.set_config(&cfg);
        sm.set_pin_dirs(Direction::Out, &[&dout_pin, &lr_clock_pin, &bit_clock_pin]);
        sm.set_pin_dirs(Direction::In, &[&din_pin]);

        // Set the `y` register up to configure the sample depth
        // The SM counts down to 0 and uses one clock cycle to set up the counter,
        // which results in bit_depth - 2 as register value.

        unsafe {
            sm.exec_instr(
                pio::InstructionOperands::SET {
                    destination: pio::SetDestination::Y,
                    data: bit_depth as u8 - 2,
                }
                .encode(),
            );

            sm.exec_instr(
                pio::InstructionOperands::IN {
                    source: pio::InSource::PINS,
                    bit_count: bit_depth as u8,
                }
                .encode(),
            ); // Shift in 1st L data

            sm.exec_instr(
                pio::InstructionOperands::IN {
                    source: pio::InSource::PINS,
                    bit_count: bit_depth as u8 - 1,
                }
                .encode(),
            ); // Shift in 1st R data modulo one bit, avoiding bit shift from #2037 in arduino-pico
        };

        Self { sm }
    }

    /// Start the i2s interface
    pub fn start(&mut self) {
        self.sm.set_enable(true);
    }

    /// Stop the i2s interface
    pub fn stop(&mut self) {
        self.sm.set_enable(false);
    }

    /// Start at the the same as other drivers
    pub fn start_batched(&mut self, b: &mut PioBatch<'d, P>) {
        b.set_enable(&mut self.sm, true);
    }

    /// Stop at the the same as other drivers
    pub fn stop_batched(&mut self, b: &mut PioBatch<'d, P>) {
        b.set_enable(&mut self.sm, false);
    }

    pub fn rx_stalled(&mut self) -> bool {
        self.sm.rx().stalled()
    }

    pub fn tx_stalled(&mut self) -> bool {
        self.sm.tx().stalled()
    }

    pub fn split(
        &'d mut self,
    ) -> (
        &'d mut StateMachineRx<'d, P, S>,
        &'d mut StateMachineTx<'d, P, S>,
    ) {
        self.sm.rx_tx()
    }
}
