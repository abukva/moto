use core::f32;

use crate::bus::{SharedFs, SharedI2c};
use bme280_rs::{AsyncBme280, Configuration, Oversampling, SensorMode};
use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Delay;
use embassy_time::{Duration, Timer};
use embedded_hal_async::delay::DelayNs;
use esp_hal::Async;
use esp_hal::i2c::master::I2c;

type BmeDev = I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>;
pub struct Temp {
    bme: AsyncBme280<BmeDev, Delay>,
}

impl Temp {
    pub async fn new(bus: &'static SharedI2c) -> Self {
        let bme_dev = I2cDevice::new(bus);
        let mut bme = AsyncBme280::new(bme_dev, Delay);

        bme.init().await.expect("BME280 init failed");

        bme.set_sampling_configuration(
            Configuration::default()
                .with_temperature_oversampling(Oversampling::Oversample1)
                .with_pressure_oversampling(Oversampling::Oversample1)
                .with_humidity_oversampling(Oversampling::Oversample1)
                .with_sensor_mode(SensorMode::Normal),
        )
        .await
        .unwrap();

        Self { bme }
    }

    pub async fn record(&mut self, fs: &'static SharedFs, delay: &mut impl DelayNs) {
        loop {
            if let Ok(temp) = self.bme.read_sample().await {
                let measurement = (
                    temp.temperature.unwrap_or(f32::NAN),
                    temp.pressure.unwrap_or(f32::NAN),
                    temp.humidity.unwrap_or(f32::NAN),
                );
                info!(
                    "temp: t={} p={} h={}",
                    measurement.0, measurement.1, measurement.2,
                );
                let _ = fs.lock().await.write_temp(measurement, delay).await;
            }
            Timer::after(Duration::from_millis(10)).await;
        }
    }
}
