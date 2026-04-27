use esp_hal::{
    Async,
    gpio::{Input, InputConfig, InputPin, Pull, interconnect::PeripheralOutput},
    peripherals::SPI2,
    spi::{
        Mode,
        master::{Config as SpiConfig, Spi},
    },
    time::Rate,
};

pub fn init_spi<'a>(
    spi: SPI2<'a>,
    sclk: impl PeripheralOutput<'a>,
    mosi: impl PeripheralOutput<'a>,
    miso: impl InputPin + 'a,
) -> Spi<'a, Async> {
    let miso = Input::new(miso, InputConfig::default().with_pull(Pull::Up));
    Spi::new(
        spi,
        SpiConfig::default()
            .with_frequency(Rate::from_khz(100))
            .with_mode(Mode::_0),
    )
    .expect("failed to configure SPI")
    .with_sck(sclk)
    .with_miso(miso)
    .with_mosi(mosi)
    .into_async()
}
