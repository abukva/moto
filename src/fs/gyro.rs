use super::BLOCK_SIZE;
use super::Fs;
use super::header::BLOCK_MAGIC;
use defmt::warn;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use sd::SdError;

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct GyroRecord {
    quaterion: [f32; 4],
    acceleration: [f32; 3],
    gyro: [f32; 3],
    heading_acc: f32,
    timestamp: u64,
}

impl GyroRecord {
    pub(super) fn new(
        quaterion: [f32; 4],
        acceleration: [f32; 3],
        gyro: [f32; 3],
        heading_acc: f32,
        timestamp: u64,
    ) -> Self {
        let mut r: Self = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
        r.quaterion = quaterion;
        r.acceleration = acceleration;
        r.gyro = gyro;
        r.heading_acc = heading_acc;
        r.timestamp = timestamp;
        r
    }

    pub fn get_value(&self) -> ([f32; 4], [f32; 3], [f32; 3], f32, u64) {
        (
            self.quaterion,
            self.acceleration,
            self.gyro,
            self.heading_acc,
            self.timestamp,
        )
    }
}

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct GyroBlock {
    records: [GyroRecord; 9],
    magic: u32,
    _pad: [u8; 4],
}
impl GyroBlock {
    pub(super) fn empty() -> Self {
        unsafe { core::mem::MaybeUninit::zeroed().assume_init() }
    }
}
const _: () = assert!(core::mem::size_of::<GyroBlock>() == 512);

impl<SPI, E> Fs<SPI>
where
    SPI: SpiDevice<u8, Error = E>,
{
    pub async fn write_gyro(
        &mut self,
        measurement: ([f32; 4], [f32; 3], [f32; 3], f32),
        delay: &mut impl DelayNs,
    ) -> Result<(), SdError<E>> {
        let (quaterion, acceleration, gyro, heading_acc) = measurement;
        let timestamp = self.init_clock + self.init_ticks.elapsed().as_nanos();

        self.gyro_buf.records[self.gyro_len] =
            GyroRecord::new(quaterion, acceleration, gyro, heading_acc, timestamp);
        self.gyro_len += 1;

        if self.gyro_len == self.gyro_buf.records.len() {
            self.gyro_buf.magic = BLOCK_MAGIC;
            let bytes: &[u8; BLOCK_SIZE as usize] = unsafe {
                &*(&self.gyro_buf as *const GyroBlock as *const [u8; BLOCK_SIZE as usize])
            };
            self.sd
                .write_block(self.header.last_block_gyro, bytes, delay)
                .await?;
            self.gyro_len = 0;
            self.header.last_block_gyro += 1;
            if self.header.last_block_gyro
                >= self.header.start_block_gyro + self.header.block_size_gyro
            {
                self.header.last_block_gyro = self.header.start_block_gyro;
                self.header.gyro_wrapped = true;
            }
            self.update_header(delay).await?;
        }

        Ok(())
    }

    pub async fn read_all_gyro<F>(&mut self, mut f: F) -> Result<(), SdError<E>>
    where
        F: FnMut(&GyroRecord),
    {
        let mut block = GyroBlock::empty();

        let last_block = if self.header.gyro_wrapped {
            self.header.start_block_gyro + self.header.block_size_gyro
        } else {
            self.header.last_block_gyro
        };

        for idx in self.header.start_block_gyro..last_block {
            let bytes: &mut [u8; 512] =
                unsafe { &mut *(&mut block as *mut GyroBlock as *mut [u8; 512]) };
            self.sd.read_block(idx, bytes).await?;
            if block.magic != BLOCK_MAGIC {
                warn!("gyro block {=u32}: bad magic 0x{=u32:x}, skipping", idx, block.magic);
                continue;
            }
            for rec in &block.records {
                f(rec);
            }
        }

        for rec in &self.gyro_buf.records[..self.gyro_len] {
            f(rec);
        }

        Ok(())
    }
}
