use super::Fs;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiDevice;
use esp_hal::time::Rate;
use sd::{SdCard, SdError};

pub const BLOCK_SIZE: u32 = 512;
pub const BLOCK_MAGIC: u32 = 0x4D_4F_54_4F;

#[repr(C)]
pub(super) struct Header {
    // Temperature blocks
    pub(super) start_block_temp: u32,
    pub(super) last_block_temp: u32,
    pub(super) block_size_temp: u32,

    // GPS blocks
    pub(super) start_block_gps: u32,
    pub(super) last_block_gps: u32,
    pub(super) block_size_gps: u32,

    // Acceleration blocks
    pub(super) start_block_gyro: u32,
    pub(super) last_block_gyro: u32,
    pub(super) block_size_gyro: u32,

    pub(super) gps_wrapped: bool,
    pub(super) temp_wrapped: bool,
    pub(super) gyro_wrapped: bool,

    pub(super) check_number: u32,
    write_count: u8,

    // 0 = no cached fix, 1 = fields below are valid.
    pub(super) last_fix_valid: u8,
    // (compiler inserts 2 bytes alignment pad here for i32)
    pub(super) last_fix_lat_e7: i32,
    pub(super) last_fix_lon_e7: i32,
    pub(super) last_fix_alt_cm: i32,

    _pad: [u8; 452],
}
const _: () = assert!(size_of::<Header>() == 512);

impl Header {
    const CHECK_NUMBER: u32 = 0x4D_4F_54_4F;
    const HEADER_WRITE_FREQ: u8 = 10;

    pub(super) fn new(temp_freq: Rate, gps_freq: Rate, gyro_freq: Rate, block_count: u32) -> Self {
        let temp_freq = temp_freq.as_hz() / 21;
        let gps_freq = gps_freq.as_hz() / 4;
        let gyro_freq = gyro_freq.as_hz() / 9;

        let per_part = block_count / (temp_freq + gps_freq + gyro_freq);

        let temp_start = 1;
        let temp_size = temp_freq * per_part;

        let gps_start = temp_start + temp_size;
        let gps_size = gps_freq * per_part;

        let gyro_start = gps_start + gps_size;
        let gyro_size = gyro_freq * per_part;

        let mut h: Self = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
        h.check_number = Self::CHECK_NUMBER;
        h.start_block_temp = temp_start;
        h.last_block_temp = temp_start;
        h.block_size_temp = temp_size;
        h.start_block_gps = gps_start;
        h.last_block_gps = gps_start;
        h.block_size_gps = gps_size;
        h.start_block_gyro = gyro_start;
        h.last_block_gyro = gyro_start;
        h.block_size_gyro = gyro_size;
        h
    }

    pub(super) async fn read_from<SPI, E>(sd: &mut SdCard<SPI>) -> Result<Option<Self>, SdError<E>>
    where
        SPI: SpiDevice<u8, Error = E>,
    {
        let mut header: Header = unsafe { core::mem::zeroed() };

        let bytes = unsafe { &mut *(&mut header as *mut Header as *mut [u8; BLOCK_SIZE as usize]) };
        sd.read_block(0, bytes).await?;

        if header.check_number == Self::CHECK_NUMBER {
            Ok(Some(header))
        } else {
            Ok(None)
        }
    }
}

impl<SPI, E> Fs<SPI>
where
    SPI: SpiDevice<u8, Error = E>,
{
    pub(super) async fn update_header(
        &mut self,
        delay: &mut impl DelayNs,
    ) -> Result<(), SdError<E>> {
        if self.header.write_count >= Header::HEADER_WRITE_FREQ {
            let bytes: &[u8; BLOCK_SIZE as usize] =
                unsafe { &*(&self.header as *const Header as *const [u8; BLOCK_SIZE as usize]) };
            self.sd.write_block(0, bytes, delay).await?;
            self.header.write_count = 0;
        } else {
            self.header.write_count += 1;
        }

        Ok(())
    }
}
