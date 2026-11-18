use variegated_log::{log_warn, log_info, log_error};
use embassy_sync::blocking_mutex::raw::{NoopRawMutex, RawMutex};
use embassy_sync::mutex::Mutex;
use embassy_sync::watch::Sender;
use embassy_time::{Duration, Instant, Timer};
use embedded_hal::digital::InputPin;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiDevice;
use embedded_hal_async::digital::Wait;
use variegated_adc_tools::ConversionParameters;
use variegated_ads124s08::{ADS124S08, ADS124S08Error};
use variegated_ads124s08::registers::{IDACMagnitude, IDACMux, PGAGain, ReferenceInput};
use variegated_ads124s08::registers::Mux;
use variegated_checkin::{CheckinDetail, CheckinStatus};
use variegated_instrumentation::{async_task_loop, CounterHandle, IndicatorHandle};
use crate::{WithTask, SensorReading};

pub enum MeasurementType {
    SingleEnded(Mux, ReferenceInput, f32),
    RatiometricLowSide(Mux, Mux, IDACMux, IDACMux, ReferenceInput, IDACMagnitude, PGAGain, f32),
    AvddBy4,
    DvddBy4,
}

pub struct Ads124S08Sensor<'a, M: RawMutex, SpiDevT: SpiDevice, InputPinT: InputPin + Wait, D: DelayNs, const N: usize, const I: usize, const J: usize> {
    ads124s08: &'a Mutex<M, ADS124S08<SpiDevT, InputPinT, D>>,
    signal: Sender<'a, NoopRawMutex, SensorReading<f32>, N>,
    measurement_type: MeasurementType,
    conversion_parameters: ConversionParameters,
    offset: f32,
    consecutive_failures: u8,
    max_consecutive_failures: u8,
    /// Failed reads of any kind since the last good one.
    ///
    /// Not `consecutive_failures`, which counts only timeouts and is zeroed by every reset
    /// attempt: that one schedules resets, and a reset says nothing about whether a reading
    /// has arrived. This one decides when the last published reading is withdrawn -- see
    /// [`Self::measure`].
    failed_reads_since_success: u8,
    last_reset_attempt: Option<Instant>,
    reset_count: u32,
    reset_backoff_ms: u32,
    counter: Option<CounterHandle<I>>,
    time_indicator: Option<IndicatorHandle<J>>,
    /// Where this sensor reports its own health. See [`Self::with_checkin`].
    ///
    /// A bare handle rather than an `Option`, unlike the two above, and **not** generic --
    /// which is the point. `CounterHandle` and `IndicatorHandle` are generic over their
    /// tables' sizes, and that is the entire reason this type carries the `I` and `J`
    /// parameters; a check-in handle adds none.
    checkin: variegated_checkin::CheckinHandle,
}

impl<'a, M: RawMutex, SpiDevT: SpiDevice, InputPinT: InputPin + Wait, D: DelayNs, const N: usize, const I: usize, const J: usize> Ads124S08Sensor<'a, M, SpiDevT, InputPinT, D, N, I, J> {
    pub fn new(
        ads124s08: &'a Mutex<M, ADS124S08<SpiDevT, InputPinT, D>>,
        signal: Sender<'a, NoopRawMutex, SensorReading<f32>, N>,
        measurement_type: MeasurementType,
        conversion_parameters: ConversionParameters,
        offset: f32,
        counter: Option<CounterHandle<I>>,
        time_indicator: Option<IndicatorHandle<J>>,
    ) -> Self {
        Ads124S08Sensor {
            ads124s08,
            signal,
            measurement_type,
            conversion_parameters,
            offset,
            consecutive_failures: 0,
            max_consecutive_failures: 3,
            failed_reads_since_success: 0,
            last_reset_attempt: None,
            reset_count: 0,
            reset_backoff_ms: 100,
            counter,
            time_indicator,
            checkin: variegated_checkin::CheckinHandle::none(),
        }
    }

    /// Report this sensor's health into a check-in slot.
    ///
    /// A caller that sets this must **not** also wrap [`WithTask::task`] in
    /// `variegated_checkin::watch`: one writer per slot, and this reports strictly more --
    /// a `watch` sees the future being polled, this sees whether the chip answered.
    pub fn with_checkin(mut self, checkin: variegated_checkin::CheckinHandle) -> Self {
        self.checkin = checkin;
        self
    }

    pub async fn measure(&mut self) {
        let mut dev = self.ads124s08.lock().await;

        let start = Instant::now();

        let res = match self.measurement_type {
            MeasurementType::SingleEnded(mux, reference_input, _) => {
                dev.measure_single_ended(mux, reference_input).await
            }
            MeasurementType::RatiometricLowSide(mux_a, mux_b, idac_mux_a, idac_mux_b, reference_input, idac_magnitude, pga_gain, _) => {
                dev.measure_ratiometric_low_side(mux_a, mux_b, idac_mux_a, idac_mux_b, reference_input, idac_magnitude, pga_gain).await
            }
            MeasurementType::AvddBy4 => {
                dev.read_avdd_by_4().await
            }
            MeasurementType::DvddBy4 => {
                dev.read_dvdd_by_4().await
            }
        };

        if let Some(counter) = self.counter {
            counter.increment();
        }

        // One `elapsed()`, read once and used: the binding and the indicator used to call
        // it separately, so the number reported was very slightly later than the one the
        // name suggested.
        let took = start.elapsed();

        if let Some(indicator) = self.time_indicator {
            indicator.set(took.as_millis());
        }

        //drop(dev);

        match res {
            Ok(raw_value) => {
                // Reset failure counter on successful read
                self.consecutive_failures = 0;
                self.failed_reads_since_success = 0;

                let val = match self.measurement_type {
                    MeasurementType::SingleEnded(_, _, v) => {
                        raw_value.externally_referenced_voltage(0.0, v)
                    }
                    MeasurementType::RatiometricLowSide(_, _, _, _, _, _, _, ref_r) => {

                        raw_value.ratiometric_resistance(ref_r)
                    }
                    MeasurementType::AvddBy4 | MeasurementType::DvddBy4 => {
                        raw_value.internally_referenced_voltage()
                    }
                };

                let transformed_val = self.conversion_parameters.convert(val + self.offset);

                let sensor_reading = SensorReading {
                    raw: val,
                    transformed: transformed_val,
                };

                self.signal.send(sensor_reading);
                self.checkin.good();
            }
            Err(e) => {
                // The gradient the retry budget already tracks, reported rather than only
                // logged: below `max_consecutive_failures` the chip is missing samples but
                // recovering, at or above it the reading this machine controls on is not
                // arriving. A PT100 that has come loose spends a moment in the first state
                // and then stays in the second.
                self.checkin.record(if self.consecutive_failures + 1 >= self.max_consecutive_failures {
                    CheckinStatus::Error(CheckinDetail::PeripheralUnresponsive)
                } else {
                    CheckinStatus::Warning(CheckinDetail::Degraded)
                });

                // **Withdraw the last reading once the chip has stopped producing new ones.**
                //
                // A `Watch` keeps its last value forever, so without this a chip that stopped
                // answering left every reader looking at the reading from just before it died --
                // a boiler controller would go on heating against a temperature that was no
                // longer true. Cleared, readers get `None`, which the controllers treat as "do
                // not heat". The next good read publishes again and heating resumes.
                //
                // Not on the first failure: a single missed sample is noise, and it is the
                // same budget the reset logic below allows before deciding the chip is stuck.
                self.failed_reads_since_success = self.failed_reads_since_success.saturating_add(1);
                if self.failed_reads_since_success == self.max_consecutive_failures {
                    // Constant text, logged once per outage rather than on every failed read.
                    log_error!("ADS124S08: repeated failed reads; withdrawing the last reading");
                }
                if self.failed_reads_since_success >= self.max_consecutive_failures {
                    self.signal.clear();
                }

                // Check if this is a read timeout error
                if matches!(e, ADS124S08Error::ReadTimeoutError) {
                    self.consecutive_failures += 1;
                    log_warn!("ADS124S08 read timeout ({}/{})", self.consecutive_failures, self.max_consecutive_failures);

                    // Check if we should attempt a reset
                    if self.consecutive_failures >= self.max_consecutive_failures {
                        log_info!("ADS124S08: Attempting auto-reset after {} consecutive timeouts", self.consecutive_failures);

                        // Check if we need to apply backoff
                        if let Some(last_reset) = self.last_reset_attempt {
                            let elapsed = Instant::now() - last_reset;
                            let backoff_duration = Duration::from_millis(self.reset_backoff_ms as u64);

                            if elapsed < backoff_duration {
                                let remaining = backoff_duration - elapsed;
                                log_info!("ADS124S08: Waiting {}ms before reset (backoff)", remaining.as_millis());
                                Timer::after(remaining).await;
                            }
                        }

                        // Re-take a lock to reset.
                        //let mut dev = self.ads124s08.lock().await;

                        // Attempt reset
                        match dev.reset().await {
                            Ok(()) => {
                                self.reset_count += 1;
                                self.consecutive_failures = 0;
                                self.last_reset_attempt = Some(Instant::now());

                                // Exponential backoff: double the backoff time up to 5 seconds
                                self.reset_backoff_ms = (self.reset_backoff_ms * 2).min(5000);

                                log_info!("ADS124S08: Reset successful (count: {}, next backoff: {}ms)",
                                              self.reset_count, self.reset_backoff_ms);
                            }
                            Err(_reset_error) => {
                                log_error!("ADS124S08: Reset failed");
                                // Reset the failure counter to prevent immediate retry
                                self.consecutive_failures = 0;
                            }
                        }
                    }
                } else {
                    // For non-timeout errors, just log them
                    log_warn!("ADS124S08: Read error (non-timeout)");
                }
            }
        }
    }
}

impl<'a, M: RawMutex, SpiDevT: SpiDevice, InputPinT: InputPin + Wait, D: DelayNs, const N: usize, const I: usize, const J: usize> WithTask for Ads124S08Sensor<'a, M, SpiDevT, InputPinT, D, N, I, J> {
    async fn task(&mut self) {
        async_task_loop!("ADS124S08 Sensor", Some(Duration::from_millis(5)), {
            self.measure().await;
        })
    }
}
