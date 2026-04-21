use crate::bus::{SharedFs, SharedI2c};
use bno080::interface::I2cInterfaceAsync;
use defmt::info;
use bno080::wrapper_async::BNO080Async;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::Delay;
use embassy_time::{Duration, Timer};
use embedded_hal_async::delay::DelayNs;
use esp_hal::Async;
use esp_hal::i2c::master::I2c;

type BnoDev = I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>;

pub struct Gyro {
    imu: BNO080Async<I2cInterfaceAsync<BnoDev>>,
}

impl Gyro {
    pub async fn new(bus: &'static SharedI2c) -> Self {
        let dev = I2cDevice::new(bus);
        let iface = I2cInterfaceAsync::alternate(dev);
        let mut imu = BNO080Async::new_with_interface(iface);

        imu.init(&mut Delay).await.expect("BNO085 init failed");
        imu.enable_rotation_vector(20)
            .await
            .expect("rotation vector");
        imu.enable_linear_accel(20).await.expect("linear accel");
        imu.enable_gyro(20).await.expect("gyro");

        Self { imu }
    }

    pub async fn record(&mut self, fs: &'static SharedFs, delay: &mut impl DelayNs) {
        let mut quat: [f32; 4];
        let mut accel: [f32; 3];
        let mut gyro: [f32; 3];
        let mut heading_acc: f32;

        loop {
            self.imu.handle_all_messages(delay, 1).await;
            quat = self.imu.rotation_quaternion().unwrap_or([0.0; 4]);
            accel = self.imu.linear_accel().unwrap_or([0.0; 3]);
            gyro = self.imu.gyro().unwrap_or([0.0; 3]);
            heading_acc = self.imu.heading_accuracy();

            info!(
                "gyro: q=[{},{},{},{}] a=[{},{},{}] g=[{},{},{}] ha={}",
                quat[0], quat[1], quat[2], quat[3],
                accel[0], accel[1], accel[2],
                gyro[0], gyro[1], gyro[2],
                heading_acc,
            );

            let _ = fs
                .lock()
                .await
                .write_gyro((quat, accel, gyro, heading_acc), delay)
                .await;
            Timer::after(Duration::from_millis(20)).await;
        }
    }
}
