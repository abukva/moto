use esp_hal::{
    Async,
    gpio::interconnect::{PeripheralInput, PeripheralOutput},
    i2c::master::{Config as I2cConfig, I2c},
    peripherals::I2C0,
    time::Rate,
};

pub fn init_i2c<'a>(
    i2c: I2C0<'a>,
    sda: impl PeripheralInput<'a> + PeripheralOutput<'a>,
    scl: impl PeripheralInput<'a> + PeripheralOutput<'a>,
) -> I2c<'a, Async> {
    I2c::new(
        i2c,
        I2cConfig::default().with_frequency(Rate::from_khz(400)),
    )
    .expect("failed to configure I2C")
    .with_sda(sda)
    .with_scl(scl)
    .into_async()
}
