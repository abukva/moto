pub mod gps;
pub mod gyro;
mod header;
pub mod temp;

use embassy_time::Instant;
use embedded_hal_async::spi::SpiDevice;
use esp_hal::time::Rate;
use gps::GPSBlock;
use gyro::GyroBlock;
use header::{BLOCK_SIZE, Header};
use sd::{SdCard, SdError};
use temp::TempBlock;

pub struct Fs<SPI: SpiDevice<u8>> {
    sd: SdCard<SPI>,
    header: Header,
    init_clock: u64,
    init_ticks: Instant,

    temp_buf: TempBlock,
    temp_len: usize,

    gyro_buf: GyroBlock,
    gyro_len: usize,

    gps_buf: GPSBlock,
    gps_len: usize,
}

impl<SPI, E> Fs<SPI>
where
    SPI: SpiDevice<u8, Error = E>,
{
    pub fn ranges(&self) -> ((u32, u32), (u32, u32), (u32, u32)) {
        (
            (self.header.start_block_gps, self.header.last_block_gps),
            (self.header.start_block_gyro, self.header.last_block_gyro),
            (self.header.start_block_temp, self.header.last_block_temp),
        )
    }

    pub async fn read_raw_block(
        &mut self,
        idx: u32,
    ) -> Result<[u8; BLOCK_SIZE as usize], SdError<E>> {
        let mut bytes = [0u8; BLOCK_SIZE as usize];
        self.sd.read_block(idx, &mut bytes).await?;
        Ok(bytes)
    }

    pub async fn write_raw_block(
        &mut self,
        idx: u32,
        bytes: &[u8; BLOCK_SIZE as usize],
        delay: &mut impl embedded_hal_async::delay::DelayNs,
    ) -> Result<(), SdError<E>> {
        self.sd.write_block(idx, bytes, delay).await
    }

    pub fn card_type(&self) -> &sd::CardType {
        self.sd.card_type()
    }

    pub async fn capacity_bytes(&mut self) -> Result<u64, SdError<E>> {
        self.sd.capacity_bytes().await
    }

    pub async fn new(
        mut sd: SdCard<SPI>,
        temp_freq: Rate,
        gps_freq: Rate,
        acc_freq: Rate,
        init_clock: u64,
        init_ticks: Instant,
    ) -> Result<Self, SdError<E>> {
        // Fake SD card: controller reports 16 GB but real flash is ~4 GB.
        // Writes past block 8_000_000 silently drop. Cap here until card is replaced.
        const REAL_CAPACITY_CAP: u32 = 8_000_000;
        let capacity = sd.capacity_bytes().await? / BLOCK_SIZE as u64;
        let block_count = (capacity as u32).min(REAL_CAPACITY_CAP);

        let header = match Header::read_from(&mut sd).await? {
            Some(h) => h,
            None => Header::new(temp_freq, gps_freq, acc_freq, block_count),
        };

        Ok(Self {
            sd,
            header,
            init_clock,
            init_ticks,

            temp_buf: TempBlock::empty(),
            temp_len: 0,

            gyro_buf: GyroBlock::empty(),
            gyro_len: 0,

            gps_buf: GPSBlock::empty(),
            gps_len: 0,
        })
    }
}
