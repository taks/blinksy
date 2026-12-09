//! # RMT-based LED Driver
//!
//! This module provides a driver for clockless LED protocols (like WS2812)
//! using the ESP32's RMT (Remote Control Module) peripheral. The RMT
//! peripheral provides hardware acceleration for generating precisely timed
//! signals, which is ideal for LED protocols.
//!
//! ## Features
//!
//! - Hardware-accelerated LED control
//! - Precise timing for WS2812 and similar protocols
//! - Blocking and async (feature "async") APIs with equivalent behavior
//!
//! ## Technical Details
//!
//! The RMT peripheral translates LED color data into a sequence of timed
//! pulses that match the protocol requirements. This implementation converts
//! each bit of color data into the corresponding high/low pulse durations
//! required by the specific LED protocol.

#[cfg(feature = "async")]
use blinksy::driver::ClocklessWriterAsync;
use blinksy::{
    driver::{clockless::ClocklessLed, ClocklessWriter},
    util::bits::{word_to_bits_msb, Word},
};
use core::{fmt::Debug, marker::PhantomData};
#[cfg(feature = "async")]
use esp_hal::Async;
use esp_hal::{
    gpio::{interconnect::PeripheralOutput, Level},
    rmt::{PulseCode, Rmt, TxChannel, TxConfig, TxError, TxInstance, CHANNEL_RAM_SIZE},
    time::Rate,
    Blocking,
};
use heapless::Vec;

use crate::util::chunked;

pub const fn rmt_buffer_size<Led: ClocklessLed>(pixel_count: usize) -> usize {
    pixel_count * Led::LED_CHANNELS.channel_count() * 8 + 1
}

/// All types of errors that can happen during the conversion and transmission
/// of LED commands
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClocklessRmtError {
    /// Raised in the event that the provided data container is not large enough
    BufferSizeExceeded,
    /// Raised if something goes wrong in the transmission
    TransmissionError(TxError),
}

pub struct ClocklessRmtBuilder<const RMT_BUFFER_SIZE: usize, Led, Rmt, Chan, Pin> {
    led: PhantomData<Led>,
    rmt: Rmt,
    channel: Chan,
    pin: Pin,
}

impl Default for ClocklessRmtBuilder<CHANNEL_RAM_SIZE, (), (), (), ()> {
    fn default() -> ClocklessRmtBuilder<CHANNEL_RAM_SIZE, (), (), (), ()> {
        ClocklessRmtBuilder {
            led: PhantomData,
            rmt: (),
            channel: (),
            pin: (),
        }
    }
}

impl<Led, Rmt, Chan, Pin> ClocklessRmtBuilder<CHANNEL_RAM_SIZE, Led, Rmt, Chan, Pin> {
    pub fn with_rmt_buffer_size<const RMT_BUFFER_SIZE: usize>(
        self,
    ) -> ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, Pin> {
        ClocklessRmtBuilder {
            led: self.led,
            rmt: self.rmt,
            channel: self.channel,
            pin: self.pin,
        }
    }
}

impl<const RMT_BUFFER_SIZE: usize, Rmt, Chan, Pin>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, (), Rmt, Chan, Pin>
{
    pub fn with_led<Led>(self) -> ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, Pin> {
        ClocklessRmtBuilder {
            led: PhantomData,
            rmt: self.rmt,
            channel: self.channel,
            pin: self.pin,
        }
    }
}

impl<const RMT_BUFFER_SIZE: usize, Led, Chan, Pin>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, (), Chan, Pin>
{
    pub fn with_rmt<Rmt>(
        self,
        rmt: Rmt,
    ) -> ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, Pin> {
        ClocklessRmtBuilder {
            led: self.led,
            rmt,
            channel: self.channel,
            pin: self.pin,
        }
    }
}

impl<const RMT_BUFFER_SIZE: usize, Led, Rmt, Pin>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, (), Pin>
{
    pub fn with_channel<Chan>(
        self,
        channel: Chan,
    ) -> ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, Pin> {
        ClocklessRmtBuilder {
            led: self.led,
            rmt: self.rmt,
            channel,
            pin: self.pin,
        }
    }
}

impl<const RMT_BUFFER_SIZE: usize, Led, Rmt, Chan>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, ()>
{
    pub fn with_pin<Pin>(
        self,
        pin: Pin,
    ) -> ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, Rmt, Chan, Pin> {
        ClocklessRmtBuilder {
            led: self.led,
            rmt: self.rmt,
            channel: self.channel,
            pin,
        }
    }
}

impl<'ch, const RMT_BUFFER_SIZE: usize, Led, Chan, Pin>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, &'ch esp_hal::rmt::Rmt<'ch, Blocking>, Chan, Pin>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    pub fn build(self) -> ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Blocking>>
    where
        Chan: TxInstance + 'ch,
        Pin: PeripheralOutput<'ch>,
    {
        ClocklessRmt::new(self.rmt, self.channel, self.pin)
    }
}

#[cfg(feature = "async")]
impl<'ch, const RMT_BUFFER_SIZE: usize, Led, Chan, Pin>
    ClocklessRmtBuilder<RMT_BUFFER_SIZE, Led, &'ch esp_hal::rmt::Rmt<'ch, Async>, Chan, Pin>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    pub fn build(self) -> ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Async>>
    where
        Chan: TxInstance + 'ch,
        Pin: PeripheralOutput<'ch>,
    {
        ClocklessRmt::async_new(self.rmt, self.channel, self.pin)
    }
}

/// RMT-based driver for clockless LED protocols.
///
/// This driver uses the ESP32's RMT peripheral to generate precisely timed
/// signals required by protocols like WS2812.
///
/// # Type Parameters
///
/// - `RMT_BUFFER_SIZE` - Size of the RMT buffer
/// - `Led` - The LED protocol implementation (must implement ClocklessLed)
/// - `TxChannel` - The RMT transmit channel
pub struct ClocklessRmt<const RMT_BUFFER_SIZE: usize, Led, TxChannel>
where
    Led: ClocklessLed,
{
    led: PhantomData<Led>,
    channel: TxChannel,
    pulses: (PulseCode, PulseCode, PulseCode),
}

impl<const RMT_BUFFER_SIZE: usize, Led, TxChannel> ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    fn tick_rate() -> Rate {
        Rate::from_mhz(1)
    }

    fn setup_pulses() -> (PulseCode, PulseCode, PulseCode) {
        let t_0h = (Led::T_0H.to_nanos() / 1_000) as u16;
        let t_0l = (Led::T_0L.to_nanos() / 1_000) as u16;
        let t_1h = (Led::T_1H.to_nanos() / 1_000) as u16;
        let t_1l = (Led::T_1L.to_nanos() / 1_000) as u16;
        let t_reset = (Led::T_RESET.to_nanos() / 1_000) as u16;

        (
            PulseCode::new(Level::High, t_0h, Level::Low, t_0l),
            PulseCode::new(Level::High, t_1h, Level::Low, t_1l),
            PulseCode::new(Level::Low, t_reset, Level::Low, 0),
        )
    }

    fn frame_pulses<const FRAME_BUFFER_SIZE: usize>(
        &self,
        frame: Vec<Led::Word, FRAME_BUFFER_SIZE>,
    ) -> impl Iterator<Item = PulseCode> {
        let pulses = self.pulses;
        frame.into_iter().flat_map(move |word| {
            word_to_bits_msb(word).map(move |bit| match bit {
                false => pulses.0,
                true => pulses.1,
            })
        })
    }
}

impl<'ch, const RMT_BUFFER_SIZE: usize, Led>
    ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Blocking>>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    /// Create a new adapter object that drives the pin using the RMT channel.
    ///
    /// # Arguments
    ///
    /// - `channel` - RMT transmit channel creator
    /// - `pin` - GPIO pin connected to the LED data line
    ///
    /// # Returns
    ///
    /// A configured ClocklessRmt instance
    pub fn new<C, O>(rmt: &'ch Rmt<'ch>, channel: C, pin: O) -> Self
    where
        C: TxInstance + 'ch,
        O: PeripheralOutput<'ch>,
    {
        let config = TxConfig::default()
            .with_tick_rate(Self::tick_rate())
            .with_idle_level(Level::Low);
        let channel = rmt.tx_channel(channel, config).unwrap().with_pin(pin);
        let pulses = Self::setup_pulses();

        Self {
            led: PhantomData,
            channel,
            pulses,
        }
    }
}

#[cfg(feature = "async")]
impl<'ch, const RMT_BUFFER_SIZE: usize, Led>
    ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Async>>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    /// Create a new adapter object that drives the pin using the RMT channel.
    ///
    /// # Arguments
    ///
    /// - `channel` - RMT transmit channel creator
    /// - `pin` - GPIO pin connected to the LED data line
    ///
    /// # Returns
    ///
    /// A configured ClocklessRmt instance
    pub fn async_new<C, O>(rmt: &'ch Rmt<'ch, Async>, channel: C, pin: O) -> Self
    where
        C: TxInstance + 'ch,
        O: PeripheralOutput<'ch>,
    {
        let config = TxConfig::default()
            .with_tick_rate(Self::tick_rate())
            .with_idle_level(Level::Low);
        let channel = rmt.async_tx_channel(channel, config).unwrap().with_pin(pin);
        let pulses = Self::setup_pulses();

        Self {
            led: PhantomData,
            channel,
            pulses,
        }
    }
}

impl<'ch, const RMT_BUFFER_SIZE: usize, Led>
    ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Blocking>>
where
    Led: ClocklessLed,
{
    /// Transmit buffer using RMT, blocking.
    ///
    /// # Arguments
    ///
    /// - `buffer` - Buffer to be transmitted
    ///
    /// # Returns
    ///
    /// Result indicating success or an error
    fn transmit_blocking(&mut self, buffer: &[PulseCode]) -> Result<(), ClocklessRmtError> {
        self.channel
            .transmit(buffer)
            .map_err(ClocklessRmtError::TransmissionError)
    }
}

#[cfg(feature = "async")]
impl<'ch, const RMT_BUFFER_SIZE: usize, Led>
    ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Async>>
where
    Led: ClocklessLed,
{
    /// Transmit buffer using RMT, async.
    ///
    /// # Arguments
    ///
    /// - `buffer` - Buffer to be transmitted
    ///
    /// # Returns
    ///
    /// Result indicating success or an error
    async fn transmit_async(&mut self, buffer: &[PulseCode]) -> Result<(), ClocklessRmtError> {
        self.channel
            .transmit_async(buffer)
            .await
            .map_err(ClocklessRmtError::TransmissionError)
    }
}

impl<'ch, const RMT_BUFFER_SIZE: usize, Led> ClocklessWriter<Led>
    for ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Blocking>>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    type Error = ClocklessRmtError;

    fn write<const FRAME_BUFFER_SIZE: usize>(
        &mut self,
        frame: Vec<Led::Word, FRAME_BUFFER_SIZE>,
    ) -> Result<(), Self::Error> {
        let rmt_pulses = self.frame_pulses(frame);
        for mut rmt_buffer in chunked::<_, RMT_BUFFER_SIZE>(rmt_pulses, RMT_BUFFER_SIZE - 1) {
            // RMT buffer must end with 0.
            rmt_buffer.push(PulseCode::end_marker()).unwrap();
            self.transmit_blocking(&rmt_buffer)?;
        }

        Ok(())
    }
}

#[cfg(feature = "async")]
impl<'ch, const RMT_BUFFER_SIZE: usize, Led> ClocklessWriterAsync<Led>
    for ClocklessRmt<RMT_BUFFER_SIZE, Led, TxChannel<'ch, Async>>
where
    Led: ClocklessLed,
    Led::Word: Word,
{
    type Error = ClocklessRmtError;

    async fn write<const FRAME_BUFFER_SIZE: usize>(
        &mut self,
        frame: Vec<Led::Word, FRAME_BUFFER_SIZE>,
    ) -> Result<(), Self::Error> {
        let rmt_pulses = self.frame_pulses(frame);
        for mut rmt_buffer in chunked::<_, RMT_BUFFER_SIZE>(rmt_pulses, RMT_BUFFER_SIZE - 1) {
            // RMT buffer must end with 0.
            rmt_buffer.push(PulseCode::end_marker()).unwrap();
            self.transmit_async(&rmt_buffer).await?;
        }

        Ok(())
    }
}
