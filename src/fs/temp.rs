use super::BLOCK_SIZE;
use super::Fs;
use super::header::BLOCK_MAGIC;
use defmt::warn;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use sd::SdError;

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct TempRecord {
    temperature: f32,
    pressure: f32,
    humidity: f32,
    timestamp: u64,
}

impl TempRecord {
    pub(super) fn new(temperature: f32, pressure: f32, humidity: f32, timestamp: u64) -> Self {
        let mut r: Self = unsafe { core::mem::MaybeUninit::zeroed().assume_init() };
        r.temperature = temperature;
        r.pressure = pressure;
        r.humidity = humidity;
        r.timestamp = timestamp;
        r
    }

    pub fn get_value(&self) -> (f32, f32, f32, u64) {
        (
            self.temperature,
            self.pressure,
            self.humidity,
            self.timestamp,
        )
    }
}

#[derive(Debug, Copy, Clone)]
#[repr(C)]
pub struct TempBlock {
    records: [TempRecord; 21],
    magic: u32,
    _pad: [u8; 4],
}
impl TempBlock {
    pub(super) fn empty() -> Self {
        unsafe { core::mem::MaybeUninit::zeroed().assume_init() }
    }
}
const _: () = assert!(core::mem::size_of::<TempBlock>() == 512);

impl<SPI, E> Fs<SPI>
where
    SPI: SpiDevice<u8, Error = E>,
{
    pub async fn write_temp(
        &mut self,
        measurement: (f32, f32, f32),
        delay: &mut impl DelayNs,
    ) -> Result<(), SdError<E>> {
        let (temperature, pressure, humidity) = measurement;
        let timestamp = self.init_clock + self.init_ticks.elapsed().as_nanos();

        self.temp_buf.records[self.temp_len] =
            TempRecord::new(temperature, pressure, humidity, timestamp);
        self.temp_len += 1;

        if self.temp_len == self.temp_buf.records.len() {
            self.temp_buf.magic = BLOCK_MAGIC;
            let bytes: &[u8; BLOCK_SIZE as usize] = unsafe {
                &*(&self.temp_buf as *const TempBlock as *const [u8; BLOCK_SIZE as usize])
            };
            self.sd
                .write_block(self.header.last_block_temp, bytes, delay)
                .await?;
            self.temp_len = 0;
            self.header.last_block_temp += 1;
            if self.header.last_block_temp
                >= self.header.start_block_temp + self.header.block_size_temp
            {
                self.header.last_block_temp = self.header.start_block_temp;
                self.header.temp_wrapped = true;
            }
            self.update_header(delay).await?;
        }

        Ok(())
    }

    pub async fn read_all_temp<F>(&mut self, mut f: F) -> Result<(), SdError<E>>
    where
        F: FnMut(&TempRecord),
    {
        let mut block = TempBlock::empty();

        let last_block = if self.header.temp_wrapped {
            self.header.start_block_temp + self.header.block_size_temp
        } else {
            self.header.last_block_temp
        };

        for idx in self.header.start_block_temp..last_block {
            let bytes: &mut [u8; 512] =
                unsafe { &mut *(&mut block as *mut TempBlock as *mut [u8; 512]) };
            self.sd.read_block(idx, bytes).await?;
            if block.magic != BLOCK_MAGIC {
                warn!("temp block {=u32}: bad magic 0x{=u32:x}, skipping", idx, block.magic);
                continue;
            }
            for rec in &block.records {
                f(rec);
            }
        }

        for rec in &self.temp_buf.records[..self.temp_len] {
            f(rec);
        }

        Ok(())
    }
}
