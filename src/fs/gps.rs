use super::BLOCK_SIZE;
use super::Fs;
use super::header::BLOCK_MAGIC;
use defmt::warn;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use sd::SdError;

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct GPSRecord {
    packet: [u8; 92],
    timestamp: u64,
}

impl GPSRecord {
    pub(super) fn new(packet: [u8; 92], timestamp: u64) -> Self {
        let mut r: Self = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
        r.packet = packet;
        r.timestamp = timestamp;
        r
    }

    pub fn get_value(&self) -> ([u8; 92], u64) {
        (self.packet, self.timestamp)
    }
}

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct GPSBlock {
    records: [GPSRecord; 4],
    magic: u32,
    _pad: [u8; 92],
}
impl GPSBlock {
    pub(super) fn empty() -> Self {
        unsafe { core::mem::MaybeUninit::zeroed().assume_init() }
    }
}
const _: () = assert!(core::mem::size_of::<GPSBlock>() == 512);

impl<SPI, E> Fs<SPI>
where
    SPI: SpiDevice<u8, Error = E>,
{
    pub async fn write_gps(
        &mut self,
        packet: [u8; 92],
        delay: &mut impl DelayNs,
    ) -> Result<(), SdError<E>> {
        let timestamp = self.init_clock + self.init_ticks.elapsed().as_nanos();

        self.gps_buf.records[self.gps_len] = GPSRecord::new(packet, timestamp);
        self.gps_len += 1;

        if self.gps_len == self.gps_buf.records.len() {
            self.gps_buf.magic = BLOCK_MAGIC;
            let bytes: &[u8; BLOCK_SIZE as usize] =
                unsafe { &*(&self.gps_buf as *const GPSBlock as *const [u8; BLOCK_SIZE as usize]) };
            self.sd
                .write_block(self.header.last_block_gps, bytes, delay)
                .await?;
            self.gps_len = 0;
            self.header.last_block_gps += 1;
            if self.header.last_block_gps
                >= self.header.start_block_gps + self.header.block_size_gps
            {
                self.header.last_block_gps = self.header.start_block_gps;
                self.header.gps_wrapped = true;
            }
            self.update_header(delay).await?;
        }

        Ok(())
    }

    pub async fn read_all_gps<F>(&mut self, mut f: F) -> Result<(), SdError<E>>
    where
        F: FnMut(&GPSRecord),
    {
        let mut block = GPSBlock::empty();

        let last_block = if self.header.gps_wrapped {
            self.header.start_block_gps + self.header.block_size_gps
        } else {
            self.header.last_block_gps
        };

        for idx in self.header.start_block_gps..last_block {
            let bytes: &mut [u8; 512] =
                unsafe { &mut *(&mut block as *mut GPSBlock as *mut [u8; 512]) };
            self.sd.read_block(idx, bytes).await?;
            if block.magic != BLOCK_MAGIC {
                warn!("gps block {=u32}: bad magic 0x{=u32:x}, skipping", idx, block.magic);
                continue;
            }
            for rec in &block.records {
                f(rec);
            }
        }

        for rec in &self.gps_buf.records[..self.gps_len] {
            f(rec);
        }

        Ok(())
    }
}
