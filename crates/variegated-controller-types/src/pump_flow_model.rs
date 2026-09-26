/// One machine's gear-pump flow model: fixed displacement per revolution, less a leak that grows
/// sublinearly with the pressure the pump is working against.
///
/// The model itself is `variegated_controller_lib::command::status::pump_flow_rate`, which says
/// why it has this shape. This is only the numbers, and **they are per machine rather than per
/// pump**: both machines run the same Fluid-o-Tech FG304, and the Silvia still leaks nearly half
/// as much again at the same pressure. Each firmware passes its own to its controller.
///
/// Not configuration and not on the wire. It describes how the machine works, so it is fixed at
/// build time next to the flowmeter's own calibration rather than stored and editable.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PumpFlowModel {
    /// Millilitres displaced per revolution.
    pub displacement_ml_per_rev: f32,
    /// Internal leakage at one bar, mL/s, scaled by pressure raised to the exponent below.
    pub leakage_coefficient: f32,
    /// How leakage grows with pressure.
    pub leakage_pressure_exponent: f32,
}

impl PumpFlowModel {
    /// Millilitres displaced per revolution: the FG200/300 series' nominal figure for 4 mm
    /// gears, rather than a fit. Both machines' pumps are FG304s -- not MG304s, which is a
    /// separate pump head this figure was once attributed to.
    ///
    /// **The Silvia measures below it.** Through an open group, at 0-0.6 bar where there is
    /// almost no pressure to drive a leak, `js45eycepkvr1jbp9ta2yf1znr` metered 0.233-0.242
    /// mL/rev across 30-70% duty, and `da98cyxj6f900r976wkh65x41r` 0.235-0.248 across 40-100%.
    /// Not the tacho: 32 pulses per revolution is the datasheet's. Unexplained so far, which is
    /// why [`Self::SILVIA`] still uses this figure.
    const FG304_DISPLACEMENT_ML_PER_REV: f32 = 0.300;

    /// Leakage grows sublinearly with pressure -- transitional rather than laminar flow through
    /// the clearances. Fitted on the GS3; 1.0 fits the same recorded shots four times worse. The
    /// Silvia's shots fit the same exponent (see [`Self::SILVIA`]), so it is shared.
    const FG304_LEAKAGE_PRESSURE_EXPONENT: f32 = 0.65;

    /// The GS3's pump.
    ///
    /// The leakage coefficient is fitted across 137 quasi-steady windows from six recorded shots
    /// spanning 1-9 bar and 490-3030 rpm, against the water counter rather than the flowmeter's
    /// rate: the rate carries a 900 ms boxcar in firmware and a centred mean in the viewer, and
    /// regressing against it inflates the coefficient by about 17%.
    pub const GS3: Self = Self {
        displacement_ml_per_rev: Self::FG304_DISPLACEMENT_ML_PER_REV,
        leakage_coefficient: 1.81,
        leakage_pressure_exponent: Self::FG304_LEAKAGE_PRESSURE_EXPONENT,
    };

    /// The Silvia's pump. Same FG304, same displacement, same exponent; it leaks about 1.45x as
    /// much.
    ///
    /// **Provisional: fitted on one shot**, `02zdrzc8wk66csqg9bapwdxkn0`, against the water
    /// counter's slope in five quasi-steady windows. Holding the GS3's exponent, the implied
    /// coefficient came out 2.61 at 3.1 bar, 2.57 at 6.5, 2.60 at 4.9, 2.65 over a 28 s hold at
    /// 4.0 and 2.71 at the 8.4-bar peak, which was the least steady of them. That it stays flat
    /// across 3-8.5 bar is what says the exponent carries over and only the coefficient differs.
    /// This is the median. A multi-shot fit, the way the GS3's was done, should replace it.
    ///
    /// The displacement is confirmed on the same shot rather than assumed: through the 4-bar
    /// hold the pump sped up from 1440 to 1507 rpm at constant pressure, which 0.3 mL/rev puts at
    /// +0.33 mL/s, and the meter rose by 0.31.
    pub const SILVIA: Self = Self {
        displacement_ml_per_rev: Self::FG304_DISPLACEMENT_ML_PER_REV,
        leakage_coefficient: 2.61,
        leakage_pressure_exponent: Self::FG304_LEAKAGE_PRESSURE_EXPONENT,
    };
}
