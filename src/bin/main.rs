#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_executor::Spawner;
use embassy_time::{Delay, Instant};
use esp_hal::{
    clock::CpuClock,
    gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull},
    rmt::Rmt,
    spi::{
        Mode,
        master::{Config as SPIConfig, Spi},
    },
    time::Rate,
    timer::timg::TimerGroup,
};
use esp_hal_smartled::{SmartLedsAdapter, smart_led_buffer};

use moto::{
    bus::{SharedFs, init_i2c_bus, init_shared_fs, init_spi_bus},
    fs::Fs,
    gps::GPS,
    gyro::Gyro,
    i2c::init_i2c,
    temp::Temp,
};
use panic_rtt_target as _;
use sd::SdCard;

esp_bootloader_esp_idf::esp_app_desc!();

#[embassy_executor::task]
async fn gps_task(mut gps: GPS<'static>, fs: &'static SharedFs) {
    let mut delay = Delay;
    gps.record(fs, &mut delay).await;
}

#[embassy_executor::task]
async fn gyro_task(mut gyro: Gyro, fs: &'static SharedFs) {
    let mut delay = Delay;
    gyro.record(fs, &mut delay).await;
}

#[embassy_executor::task]
async fn temp_task(mut temp: Temp, fs: &'static SharedFs) {
    let mut delay = Delay;
    temp.record(fs, &mut delay).await;
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) {
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let mut delay = Delay;

    //Embassy initialization

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    info!("Embassy initialized!");

    // SPI init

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

    // SD card preinit

    SdCard::preinit(&mut spi, &mut cs).await.unwrap();

    // SPI bus

    let spi_bus = init_spi_bus(spi);
    let sd_dev = SpiDevice::new(spi_bus, cs);

    // SD init

    let sd = SdCard::init(sd_dev, &mut delay).await.unwrap();

    info!("Init complete!");

    // Increase SPI freq after init

    spi_bus
        .lock()
        .await
        .apply_config(
            &SPIConfig::default()
                .with_frequency(Rate::from_mhz(10))
                .with_mode(Mode::_0),
        )
        .unwrap();

    info!("Frequency raised to 10MHz");

    // I2C init

    let i2c = init_i2c(peripherals.I2C0, peripherals.GPIO0, peripherals.GPIO20);
    let i2c_bus = init_i2c_bus(i2c);

    // GPS init
    let mut gps = GPS::new(peripherals.UART1, peripherals.GPIO6, peripherals.GPIO7).await;
    info!("GPS init done");

    // BNO085 init
    let imu = Gyro::new(i2c_bus).await;
    info!("BNO085 init done");

    // BME280 init
    let bme = Temp::new(i2c_bus).await;
    info!("BME280 init done");

    let rmt = Rmt::new(peripherals.RMT, Rate::from_mhz(80)).unwrap();
    let mut rmt_buffer = smart_led_buffer!(1);
    let mut fix_led = SmartLedsAdapter::new(rmt.channel0, peripherals.GPIO8, &mut rmt_buffer);

    info!("Waiting for GPS fix (blocking)...");
    //let begin_time = 0;
    let begin_time = gps.get_time(&mut fix_led).await;
    info!("GPS fix acquired, unix_ns={=u64}", begin_time);

    // FS init
    let fs = Fs::new(
        sd,
        Rate::from_hz(100),
        Rate::from_hz(10),
        Rate::from_hz(50),
        begin_time,
        Instant::now(),
    )
    .await
    .unwrap();
    let fs = init_shared_fs(fs);
    info!("Fs ready");

    spawner.spawn(gps_task(gps, fs)).unwrap();
    spawner.spawn(gyro_task(imu, fs)).unwrap();
    spawner.spawn(temp_task(bme, fs)).unwrap();
    info!("All tasks spawned");
}
