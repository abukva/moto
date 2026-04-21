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
use embassy_time::{Delay, Duration, Instant, Timer};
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
use moto::{bus::init_spi_bus, fs::Fs};
use panic_rtt_target as _;
use sd::SdCard;
use ublox::proto23::{PacketRef, Proto23};
use ublox::UbxProtocol;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    rtt_target::rtt_init_defmt!();
    info!("read: boot");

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
    info!("read: SD preinit OK");

    let spi_bus = init_spi_bus(spi);
    let sd_dev = SpiDevice::new(spi_bus, cs);
    let sd = SdCard::init(sd_dev, &mut delay).await.unwrap();
    info!("read: SD init OK");

    spi_bus
        .lock()
        .await
        .apply_config(
            &SPIConfig::default()
                .with_frequency(Rate::from_mhz(10))
                .with_mode(Mode::_0),
        )
        .unwrap();

    let mut fs = Fs::new(
        sd,
        Rate::from_hz(100),
        Rate::from_hz(10),
        Rate::from_hz(50),
        0,
        Instant::now(),
    )
    .await
    .unwrap();
    info!("read: Fs ready");

    let ((gps_s, gps_l), (gyro_s, gyro_l), (temp_s, temp_l)) = fs.ranges();
    info!(
        "ranges: gps={=u32}..{=u32} gyro={=u32}..{=u32} temp={=u32}..{=u32}",
        gps_s, gps_l, gyro_s, gyro_l, temp_s, temp_l,
    );
    info!("card_type: {}", fs.card_type());

    info!("--- GPS BEGIN ---");
    info!(
        "local_ts_ns,utc_year,utc_month,utc_day,utc_hour,utc_min,utc_sec,utc_nanosec,\
         fix_type,num_sat,lat_deg,lon_deg,height_msl_m,h_acc_m,v_acc_m,\
         ground_speed_mps,heading_deg,speed_acc_mps,heading_acc_deg,pdop"
    );
    let mut gps_count: u32 = 0;
    fs.read_all_gps(|r| {
        let (packet, ts) = r.get_value();
        match Proto23::match_packet(1, 0x07, &packet) {
            Ok(PacketRef::NavPvt(p)) => {
                info!(
                    "GPS,{=u64},{=u16},{=u8},{=u8},{=u8},{=u8},{=u8},{=i32},{=u8},{=u8},{},{},{},{},{},{},{},{},{},{}",
                    ts,
                    p.year(), p.month(), p.day(),
                    p.hour(), p.min(), p.sec(), p.nanosec(),
                    p.fix_type() as u8, p.num_satellites(),
                    p.latitude(), p.longitude(), p.height_msl(),
                    p.horizontal_accuracy(), p.vertical_accuracy(),
                    p.ground_speed_2d(), p.heading_motion(),
                    p.speed_accuracy(), p.heading_accuracy(), p.pdop(),
                );
                gps_count += 1;
            }
            Ok(_) => info!("GPS,decode-error: unexpected packet variant"),
            Err(_) => info!("GPS,decode-error: bad payload"),
        }
    })
    .await
    .unwrap();
    info!("--- GPS END (records={=u32}) ---", gps_count);

    info!("--- GYRO BEGIN ---");
    info!("local_ts_ns,qw,qx,qy,qz,ax,ay,az,gx,gy,gz,heading_acc");
    let mut gyro_count: u32 = 0;
    fs.read_all_gyro(|r| {
        let (q, a, g, h, ts) = r.get_value();
        info!(
            "GYRO,{=u64},{},{},{},{},{},{},{},{},{},{},{}",
            ts, q[0], q[1], q[2], q[3], a[0], a[1], a[2], g[0], g[1], g[2], h
        );
        gyro_count += 1;
    })
    .await
    .unwrap();
    info!("--- GYRO END (records={=u32}) ---", gyro_count);

    info!("--- TEMP BEGIN ---");
    info!("local_ts_ns,temperature_c,pressure_pa,humidity_pct");
    let mut temp_count: u32 = 0;
    fs.read_all_temp(|r| {
        let (t, p, h, ts) = r.get_value();
        info!("TEMP,{=u64},{},{},{}", ts, t, p, h);
        temp_count += 1;
    })
    .await
    .unwrap();
    info!("--- TEMP END (records={=u32}) ---", temp_count);

    info!("read: done");
    loop {
        Timer::after(Duration::from_secs(3600)).await;
    }
}
