#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_time::{Delay, Duration, Timer};
use esp_hal::{
    clock::CpuClock,
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    spi::{
        Mode,
        master::{Config as SPIConfig, Spi},
    },
    time::Rate,
    timer::timg::TimerGroup,
};
use moto::bus::init_spi_bus;
use panic_rtt_target as _;
use sd::SdCard;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    let mut delay = Delay;

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    let sclk = peripherals.GPIO2;
    let mosi = peripherals.GPIO1;
    let mut cs = Output::new(peripherals.GPIO19, Level::High, OutputConfig::default());
    let miso = Input::new(
        peripherals.GPIO3,
        InputConfig::default().with_pull(Pull::Up),
    );

    let mut spi = Spi::new(
        peripherals.SPI2,
        SPIConfig::default()
            .with_frequency(Rate::from_khz(100))
            .with_mode(Mode::_0),
    )
    .unwrap()
    .with_sck(sclk)
    .with_miso(miso)
    .with_mosi(mosi)
    .into_async();

    SdCard::preinit(&mut spi, &mut cs).await.unwrap();

    let spi_bus = init_spi_bus(spi);
    let sd_dev = SpiDevice::new(spi_bus, cs);
    let mut sd = SdCard::init(sd_dev, &mut delay).await.unwrap();

    let zero = [0u8; 512];
    sd.write_block(0, &zero, &mut delay).await.unwrap();

    info!("Block 0 erased");

    loop {
        Timer::after(Duration::from_secs(3600)).await;
    }
}
