use crate::{bus::SharedFs, fs::peek_last_fix};
use defmt::info;
use embassy_time::{Duration, Timer};
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice as HalSpiDevice};
use esp_hal::{
    Async,
    gpio::interconnect::{PeripheralInput, PeripheralOutput},
    peripherals::UART1,
    uart::{Config as UartConfig, Uart},
};
use sd::SdCard;
use smart_leds::{RGB8, SmartLedsWrite};
use ublox::{
    FixedBuffer, Parser, ParserBuilder, UbxPacket,
    aid_ini::AidIniBuilder,
    cfg_msg::CfgMsgSinglePortBuilder,
    cfg_navx5::{CfgNavX5Builder, CfgNavX5Params1, CfgNavX5Params2},
    cfg_prt::{
        CfgPrtUartBuilder, DataBits, InProtoMask, OutProtoMask, Parity, StopBits, UartMode,
        UartPortId,
    },
    cfg_rate::{AlignmentToReferenceTime, CfgRateBuilder},
    nav_pvt::{
        common::NavPvtValidFlags,
        proto23::{NavPvt, NavPvtRef},
    },
    proto23::{PacketRef, Proto23},
};

pub struct GPS<'a> {
    pub uart: Uart<'a, Async>,
    parser: Parser<FixedBuffer<256>>,
    rx: [u8; 128],
}

impl<'a> GPS<'a> {
    /// Initialize the receiver and apply the warm-start hint from SD if
    /// one is cached on block 0.
    ///
    /// Steps, in order:
    ///   1. UART config + boot delay
    ///   2. CFG-PRT, CFG-RATE, CFG-MSG (NavPvt), CFG-NAVX5 (AOP enable)
    ///   3. peek block 0 — if `last_fix_valid`, blink the LED blue twice
    ///      and send UBX-AID-INI with the cached lat/lon/alt
    pub async fn new<SPI, E, W>(
        uart: UART1<'a>,
        rx: impl PeripheralInput<'a>,
        tx: impl PeripheralOutput<'a>,
        sd: &mut SdCard<SPI>,
        led: &mut W,
    ) -> Self
    where
        SPI: HalSpiDevice<u8, Error = E>,
        W: SmartLedsWrite,
        RGB8: Into<W::Color>,
    {
        let mut uart = Uart::new(uart, UartConfig::default().with_baudrate(9600))
            .unwrap()
            .with_rx(rx)
            .with_tx(tx)
            .into_async();

        // Let the module finish booting before we send anything.
        Timer::after(Duration::from_secs(1)).await;

        let cfg_prt = CfgPrtUartBuilder {
            portid: UartPortId::Uart1,
            reserved0: 0,
            tx_ready: 0,
            mode: UartMode::new(DataBits::Eight, Parity::None, StopBits::One),
            baud_rate: 9600,
            in_proto_mask: InProtoMask::UBLOX,
            out_proto_mask: OutProtoMask::UBLOX,
            flags: 0,
            reserved5: 0,
        }
        .into_packet_bytes();

        uart.write_async(&cfg_prt).await.unwrap();
        Timer::after(Duration::from_millis(100)).await;

        let cfg_rate = CfgRateBuilder {
            measure_rate_ms: 100,
            nav_rate: 1,
            time_ref: AlignmentToReferenceTime::Gps,
        }
        .into_packet_bytes();
        uart.write_async(&cfg_rate).await.unwrap();
        Timer::after(Duration::from_millis(100)).await;

        let cfg_msg = CfgMsgSinglePortBuilder::set_rate_for::<NavPvt>(1).into_packet_bytes();
        uart.write_async(&cfg_msg).await.unwrap();
        Timer::after(Duration::from_millis(100)).await;

        let cfg_navx5 = CfgNavX5Builder {
            version: 2,
            mask1: CfgNavX5Params1::AOP_CFG,
            mask2: CfgNavX5Params2::empty(),
            aop_cfg: 1,
            ..Default::default()
        }
        .into_packet_bytes();
        uart.write_async(&cfg_navx5).await.unwrap();
        Timer::after(Duration::from_millis(100)).await;

        let mut gps = Self {
            uart,
            parser: ParserBuilder::new()
                .with_protocol::<Proto23>()
                .with_fixed_buffer::<256>(),
            rx: [0u8; 128],
        };

        // Warm-start: if SD has a cached fix, hint it to the receiver.
        // Errors reading the SD are non-fatal — we just skip the hint.
        if let Some(fix) = peek_last_fix(sd).await.ok().flatten() {
            info!(
                "Cached fix loaded: lat_e7={=i32} lon_e7={=i32} alt_cm={=i32}",
                fix.lat_e7, fix.lon_e7, fix.alt_cm
            );
            for _ in 0..2 {
                let _ = led.write([RGB8::new(0, 0, 16)]);
                Timer::after(Duration::from_millis(200)).await;
                let _ = led.write([RGB8::new(0, 0, 0)]);
                Timer::after(Duration::from_millis(200)).await;
            }
            gps.inject_aid_ini(fix.lat_e7, fix.lon_e7, fix.alt_cm).await;
            info!("AID-INI position hint sent");
        } else {
            info!("No cached fix on SD");
        }

        gps
    }

    pub async fn inject_aid_ini(&mut self, lat_e7: i32, lon_e7: i32, alt_cm: i32) {
        let pkt = AidIniBuilder {
            ecef_x_or_lat: lat_e7,
            ecef_y_or_lon: lon_e7,
            ecef_z_or_alt: alt_cm,
            pos_accuracy: 10_000 * 100, // 10 km expressed in cm
            flags: (1 << 0) | (1 << 5),
            ..Default::default()
        }
        .into_packet_bytes();
        // Best-effort; if UART write fails the module just won't get the hint.
        let _ = self.uart.write_async(&pkt).await;
        Timer::after(Duration::from_millis(100)).await;
    }

    pub async fn get_time<W>(&mut self, led: &mut W) -> u64
    where
        W: SmartLedsWrite,
        RGB8: Into<W::Color>,
    {
        let _ = led.write([RGB8::new(16, 0, 0)]);
        loop {
            let n = match self.uart.read_async(&mut self.rx).await {
                Ok(n) => n,
                Err(_) => continue,
            };

            let mut it = self.parser.consume_ubx(&self.rx[..n]);

            while let Some(frame) = it.next() {
                let Ok(pkt) = frame else { continue };

                if let UbxPacket::Proto23(PacketRef::NavPvt(p)) = pkt {
                    let required = NavPvtValidFlags::VALID_DATE
                        | NavPvtValidFlags::VALID_TIME
                        | NavPvtValidFlags::FULLY_RESOLVED;
                    info!(
                        "get_time: fix={=u8} sats={=u8} valid_date={} valid_time={} fully_resolved={}",
                        p.fix_type() as u8,
                        p.num_satellites(),
                        p.valid().contains(NavPvtValidFlags::VALID_DATE),
                        p.valid().contains(NavPvtValidFlags::VALID_TIME),
                        p.valid().contains(NavPvtValidFlags::FULLY_RESOLVED),
                    );
                    if p.valid().contains(required) {
                        if let Some(ns) = pvt_to_unix_ns(&p) {
                            let _ = led.write([RGB8::new(0, 0, 0)]);
                            return ns;
                        };
                    }
                }
            }
        }
    }

    pub async fn record(&mut self, fs: &'static SharedFs, delay: &mut impl DelayNs) {
        loop {
            let n = match self.uart.read_async(&mut self.rx).await {
                Ok(n) => n,
                Err(_) => continue,
            };

            let mut it = self.parser.consume_ubx(&self.rx[..n]);
            while let Some(frame) = it.next() {
                let Ok(pkt) = frame else { continue };

                if let UbxPacket::Proto23(PacketRef::NavPvt(p)) = pkt {
                    info!(
                        "gps: fix={=u8} sats={=u8} lat={} lon={}",
                        p.fix_type() as u8,
                        p.num_satellites(),
                        p.latitude(),
                        p.longitude(),
                    );

                    // Only update the position cache when the fix is
                    // actually usable: 2D/3D/GNSS+DR AND llh not flagged
                    // invalid. A time-only fix (fix_type=5) satisfies
                    // neither and would poison the cache with garbage
                    // that next boot's AID-INI would then rely on.
                    let ft = p.fix_type() as u8;
                    let position_valid = matches!(ft, 2..=4) && !p.flags3().invalid_llh();
                    let lat_e7 = (p.latitude() * 1e7) as i32;
                    let lon_e7 = (p.longitude() * 1e7) as i32;
                    let alt_cm = (p.height_msl() * 100.0) as i32;

                    let Ok(bytes): Result<[u8; 92], _> = p.as_bytes().try_into() else {
                        continue;
                    };

                    // One lock covers both the record write and the
                    // in-memory cache update. The SD write to block 0
                    // itself happens later, piggy-backed on the next
                    // `update_header` tick inside `write_gps`.
                    let mut guard = fs.lock().await;
                    if guard.write_gps(bytes, delay).await.is_err() {
                        continue;
                    }
                    if position_valid {
                        guard.set_last_fix(lat_e7, lon_e7, alt_cm);
                    }
                }
            }
        }
    }
}

fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u32;
    let doy = (153 * if m > 2 { m - 3 } else { m + 9 } + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era as i64 * 146_097 + doe as i64 - 719_468
}

fn pvt_to_unix_ns(p: &NavPvtRef<'_>) -> Option<u64> {
    let required = NavPvtValidFlags::VALID_DATE
        | NavPvtValidFlags::VALID_TIME
        | NavPvtValidFlags::FULLY_RESOLVED;
    if !p.valid().contains(required) {
        return None;
    }

    let days = days_from_civil(p.year() as i32, p.month() as u32, p.day() as u32);
    let secs = days * 86_400 + p.hour() as i64 * 3600 + p.min() as i64 * 60 + p.sec() as i64;

    let ns = secs * 1_000_000_000 + p.nanosec() as i64;

    if ns < 0 { None } else { Some(ns as u64) }
}
