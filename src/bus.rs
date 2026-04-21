use crate::fs::Fs;
use embassy_embedded_hal::shared_bus::asynch::{i2c::I2cDevice, spi::SpiDevice};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use esp_hal::{Async, gpio::Output, i2c::master::I2c, spi::master::Spi};
use static_cell::StaticCell;

pub type SdSpiDevice =
    SpiDevice<'static, CriticalSectionRawMutex, Spi<'static, Async>, Output<'static>>;
pub type I2cDev = I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>;

pub type SharedFs = Mutex<CriticalSectionRawMutex, Fs<SdSpiDevice>>;
pub type SharedSpi = Mutex<CriticalSectionRawMutex, Spi<'static, Async>>;
pub type SharedI2c = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;

pub fn init_shared_fs(fs: Fs<SdSpiDevice>) -> &'static SharedFs {
    static SLOT: StaticCell<SharedFs> = StaticCell::new();
    SLOT.init(Mutex::new(fs))
}

pub fn init_spi_bus(spi: Spi<'static, Async>) -> &'static SharedSpi {
    static BUS: StaticCell<SharedSpi> = StaticCell::new();
    BUS.init(Mutex::new(spi))
}

pub fn init_i2c_bus(i2c: I2c<'static, Async>) -> &'static SharedI2c {
    static BUS: StaticCell<SharedI2c> = StaticCell::new();
    BUS.init(Mutex::new(i2c))
}
