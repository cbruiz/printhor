//! GCode input parsing and processing
mod gcode_multiplexed_io;
mod gcode_parser;
mod gcode_processor;
#[cfg(feature = "with-eeprom")]
pub mod settings_store;

pub use gcode_parser::{GCodeLineParser, GCodeLineParserError, ParseFailure};
pub use gcode_processor::GCodeProcessor;
pub use gcode_processor::LineBuf;
#[cfg(laser_spindle_tool)]
pub use gcode_processor::{LASER_SPINDLE_TOOL, laser_spindle_selected};
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
pub(crate) use gcode_processor::M105_CAPACITY;
#[cfg(feature = "with-fan-extra-1")]
pub use gcode_processor::{fan_extra1_power, FAN_EXTRA1_AUTO_POWER, FAN_EXTRA1_MANUAL_POWER};
/// The drivers wait it after the power on at boot (see `task_trinamic`)
#[cfg(all(feature = "with-ps-on", feature = "with-ps-on-default-on", feature = "with-motion", feature = "with-trinamic"))]
pub(crate) use gcode_processor::PSU_POWERUP_DELAY_MS;

pub use gcode_multiplexed_io::{GCodeMultiplexedInputStream, InputEvent};
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    feature = "with-serial-port-2",
    feature = "with-print-job"
))]
pub use gcode_multiplexed_io::GCodeInputStream;
use printhor_hwa_common::math::{Real, TVector};
#[allow(unused_imports)] // Unused when no axis is enabled
use printhor_hwa_common::CoordSel;
use printhor_hwa_common::EventStatus;
use strum::{AsRefStr, VariantNames};

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[cfg_attr(feature = "native", derive(Debug))]
#[allow(unused)]
pub enum CodeExecutionSuccess {
    /// Immediately executed
    OK,
    /// Immediately executed and reported
    CONSUMED,
    /// Queued but assumed it will be executed not too long, so practically same as OK
    QUEUED,
    /// Executed but it will take time to get a final response. EventStatus contains the needed flags to wait for
    DEFERRED(EventStatus),
}

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[derive(PartialEq, Debug)]
pub enum CodeExecutionFailure {
    /// Cannot perform because there is the same or something else running
    BUSY,
    /// Generic internal error
    ERR,
    /// Cannot perform because requires homing before
    HomingRequired,
    /// Cannot perform because requires homing before
    PowerRequired,
    /// Specific internal error: Numerical computation issue (division by 0, sqrt(x<0) or any other kind of ambiguity)
    NumericalError,
    /// The GCode is considered, but not yet implemented
    NotYetImplemented,
    /// Refused: the start-up failed and the firmware cannot recover from it (see
    /// `hwa::raise_init_failure`)
    InitFailure,
}

pub type CodeExecutionResult = Result<CodeExecutionSuccess, CodeExecutionFailure>;

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct S {
    pub s: Option<Real>,
}

impl S {
    pub const fn new() -> Self {
        Self { s: None }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct SJ {
    pub s: Option<Real>,
    /// The jerk of every motion axis (the extruder excluded)
    pub j: Option<Real>,
    /// The jerk per axis (`E X Y Z...`), applied after `J`. The `J` word is always the jerk of every
    /// motion axis (the J axis included), so `J` first and then the other axes leaves each axis at
    /// its own value
    pub axes: EXYZ,
}

impl SJ {
    pub const fn new() -> Self {
        Self { s: None, j: None, axes: EXYZ::new() }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct N {
    pub n: Option<Real>,
}

impl N {
    pub const fn new() -> Self {
        Self { n: None }
    }
}

/// Declares a simple GCode argument holder made of optional [Real] words.
macro_rules! gcode_args {
    ($(#[$meta:meta])* $name:ident { $($field:ident),+ $(,)? }) => {
        $(#[$meta])*
        #[derive(Clone, Debug)]
        #[cfg_attr(test, derive(PartialEq))]
        pub struct $name {
            $(pub $field: Option<Real>,)+
        }

        impl $name {
            pub const fn new() -> Self {
                Self { $($field: None,)+ }
            }
        }
    };
}

gcode_args!(
    /// `S` and `P` words. Used by G4 (S=seconds, P=milliseconds) and M302 (S=min temp, P=allow
    /// cold extrusion)
    SP { s, p }
);

gcode_args!(
    /// M106 words: `S`=power [0-255], `P`=fan index, `D`=dynamic power of the layer fan (`D1` on:
    /// `S` is then its minimum, rising with the speed; `D0` off. It persists until changed, see
    /// `hwa::controllers::adaptive_fan_thousandths`)
    SPD { s, p, d }
);

gcode_args!(
    /// M220 feed rate percentage: `S`=percentage, `B`=back up the current one, `R`=restore the
    /// backed up one (`B` and `R` are flags: any value, or none, sets them)
    SBR { s, b, r }
);

gcode_args!(
    /// M221 flow percentage: `S`=percentage, `T`=extruder index
    ST { s, t }
);

gcode_args!(
    /// `S` and `R` words. Used by M109/M190 (S=wait while heating, R=wait heating and cooling)
    SR { s, r }
);

gcode_args!(
    /// M109 with more than one extruder: [SR] and `T`=extruder (the active one without it)
    SRT { s, r, t }
);

gcode_args!(
    /// M301 with more than one extruder: [PID] and `E`=extruder (0 without it)
    EPID { e, p, i, d }
);

cfg_if::cfg_if! {
    if #[cfg(multi_extruder)] {
        /// The words of M104: `S`, and `T` (the extruder) with more than one
        pub type HotEndS = ST;
        /// The words of M109: `S` and `R`, and `T` (the extruder) with more than one
        pub type HotEndSR = SRT;
        /// The words of M301: the PID constants, and `E` (the extruder) with more than one
        pub type HotEndPID = EPID;
    }
    else {
        /// The words of M104: `S`, and `T` (the extruder) with more than one
        pub type HotEndS = S;
        /// The words of M109: `S` and `R`, and `T` (the extruder) with more than one
        pub type HotEndSR = SR;
        /// The words of M301: the PID constants, and `E` (the extruder) with more than one
        pub type HotEndPID = PID;
    }
}

gcode_args!(
    /// `P` and `R` words. Used by M73 (P=progress percentage, R=remaining minutes)
    PR { p, r }
);

gcode_args!(
    /// PID constants (M301 hot-end, M304 hot-bed)
    PID { p, i, d }
);

gcode_args!(
    /// M303 PID autotune: `E`=heater index (-1 = bed, -2 = chamber), `S`=target temperature, `C`=cycles,
    /// `U`=use (apply) the result (a flag: `U` alone is `U1`)
    ESC { e, s, c, u }
);

gcode_args!(
    /// M204 acceleration: `S`=print and travel, `P`=print, `R`=retract (extruder-only moves),
    /// `T`=travel (all in world units/s²)
    SPRT { s, p, r, t }
);

gcode_args!(
    /// M207/M208 firmware retraction: `S`=length, `F`=feed rate (world units/min), `Z`=z-hop
    SFZ { s, f, z }
);

gcode_args!(
    /// M420 bed leveling: `S`=apply the mesh (1) or not (0), `V`=report the mesh (a flag, also with
    /// a value), `Z`=fade height (world units, 0: no fade)
    SVZ { s, v, z }
);

gcode_args!(
    /// M200 volumetric extrusion: `D`=filament diameter (`D0` disables), `S`=enable (1) or
    /// disable (0), `L`=volumetric flow limit (world units³/s, 0 = unlimited), `T`=extruder index
    DSLT { d, s, l, t }
);

#[cfg(feature = "with-pressure-advance")]
gcode_args!(
    /// M900 pressure advance: `K`=factor (seconds, 0 disables it), `T`=extruder index
    KT { k, t }
);

#[cfg(feature = "with-pressure-advance")]
gcode_args!(
    /// M572 pressure advance (RepRapFirmware, Prusa): `S`=factor (seconds, 0 disables it),
    /// `D`=extruder index
    DS { d, s }
);

#[cfg(feature = "with-input-shaping")]
gcode_args!(
    /// M593 input shaping: `F`=frequency (Hz, 0 disables it), `D`=damping ratio, `T`=type (0 ZV,
    /// 1 EI, 2 MZV, 3 ZVD); `X`, `Y`: the axes set (flags: none means both)
    DFTXY { d, f, t, x, y }
);

#[cfg(laser_spindle_tool)]
gcode_args!(
    /// M218 tool offset: `T`=tool (the laser/spindle, its index by default), `X`, `Y`, `Z`=its tip
    /// relative to the probe, or to the nozzle tip without a probe (world units)
    TXYZ { t, x, y, z }
);

/// Arc move (G2/G3) in the selected plane (G17 XY, G18 ZX, G19 YZ).
///
/// `I`, `J` and `K` are the center offsets along X, Y and Z relative to the start point (those of
/// the axes of the plane: I/J, K/I or J/K). `R` is the radius (alternative form). The coordinate of
/// the axis normal to the plane, when given, makes it a helix
#[cfg(all(feature = "with-arcs", feature = "with-motion"))]
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct ARC {
    pub coords: EFSXYZ,
    pub i: Option<Real>,
    pub j: Option<Real>,
    pub k: Option<Real>,
    pub r: Option<Real>,
}

#[cfg(all(feature = "with-arcs", feature = "with-motion"))]
impl ARC {
    pub const fn new() -> Self {
        Self {
            coords: EFSXYZ::new(),
            i: None,
            j: None,
            k: None,
            r: None,
        }
    }
}

/// Cubic Bézier spline move (G5) in the XY plane (only with G17, as LinuxCNC).
///
/// `I`/`J`: offset of the first control point relative to the start point. `P`/`Q`: offset of the
/// second control point relative to the end point.
#[cfg(all(feature = "with-beziers", feature = "with-motion"))]
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct BEZIER {
    pub coords: EFSXYZ,
    pub i: Option<Real>,
    pub j: Option<Real>,
    pub p: Option<Real>,
    pub q: Option<Real>,
}

#[cfg(all(feature = "with-beziers", feature = "with-motion"))]
impl BEZIER {
    pub const fn new() -> Self {
        Self {
            coords: EFSXYZ::new(),
            i: None,
            j: None,
            p: None,
            q: None,
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct EXYZ {
    #[cfg(feature = "with-e-axis")]
    pub e: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    //
    #[cfg(feature = "with-a-axis")]
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl EXYZ {
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }
}

impl Into<TVector<Real>> for &EXYZ {
    fn into(self) -> TVector<Real> {
        self.clone().into()
    }
}

impl Into<TVector<Real>> for EXYZ {
    fn into(self) -> TVector<Real> {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            self.e,
            #[cfg(feature = "with-x-axis")]
            self.x,
            #[cfg(feature = "with-y-axis")]
            self.y,
            #[cfg(feature = "with-z-axis")]
            self.z,
            //
            #[cfg(feature = "with-a-axis")]
            self.a,
            #[cfg(feature = "with-b-axis")]
            self.b,
            #[cfg(feature = "with-c-axis")]
            self.c,
            //
            #[cfg(feature = "with-i-axis")]
            self.i,
            #[cfg(feature = "with-j-axis")]
            self.j,
            #[cfg(feature = "with-k-axis")]
            self.k,
            //
            #[cfg(feature = "with-u-axis")]
            self.u,
            #[cfg(feature = "with-v-axis")]
            self.v,
            #[cfg(feature = "with-w-axis")]
            self.w,
        )
    }
}

impl From<TVector<Real>> for EXYZ {
    fn from(_v: TVector<Real>) -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: _v.get_coord(CoordSel::E),
            #[cfg(feature = "with-x-axis")]
            x: _v.get_coord(CoordSel::X),
            #[cfg(feature = "with-y-axis")]
            y: _v.get_coord(CoordSel::Y),
            #[cfg(feature = "with-z-axis")]
            z: _v.get_coord(CoordSel::Z),
            //
            #[cfg(feature = "with-a-axis")]
            a: _v.get_coord(CoordSel::A),
            #[cfg(feature = "with-b-axis")]
            b: _v.get_coord(CoordSel::B),
            #[cfg(feature = "with-c-axis")]
            c: _v.get_coord(CoordSel::C),
            //
            #[cfg(feature = "with-i-axis")]
            i: _v.get_coord(CoordSel::I),
            #[cfg(feature = "with-j-axis")]
            j: _v.get_coord(CoordSel::J),
            #[cfg(feature = "with-k-axis")]
            k: _v.get_coord(CoordSel::K),
            //
            #[cfg(feature = "with-u-axis")]
            u: _v.get_coord(CoordSel::U),
            #[cfg(feature = "with-v-axis")]
            v: _v.get_coord(CoordSel::V),
            #[cfg(feature = "with-w-axis")]
            w: _v.get_coord(CoordSel::W),
        }
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for EXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "X_Y_Z_E")
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct FXYZ {
    pub f: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    #[cfg(feature = "with-a-axis")]
    //
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl FXYZ {
    pub const fn new() -> Self {
        Self {
            f: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }
}

impl Into<TVector<Real>> for &FXYZ {
    fn into(self) -> TVector<Real> {
        self.clone().into()
    }
}

impl Into<TVector<Real>> for FXYZ {
    fn into(self) -> TVector<Real> {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            None,
            //
            #[cfg(feature = "with-x-axis")]
            self.x,
            #[cfg(feature = "with-y-axis")]
            self.y,
            #[cfg(feature = "with-z-axis")]
            self.z,
            //
            #[cfg(feature = "with-a-axis")]
            self.a,
            #[cfg(feature = "with-b-axis")]
            self.b,
            #[cfg(feature = "with-c-axis")]
            self.c,
            //
            #[cfg(feature = "with-i-axis")]
            self.i,
            #[cfg(feature = "with-j-axis")]
            self.j,
            #[cfg(feature = "with-k-axis")]
            self.k,
            //
            #[cfg(feature = "with-u-axis")]
            self.u,
            #[cfg(feature = "with-v-axis")]
            self.v,
            #[cfg(feature = "with-w-axis")]
            self.w,
        )
    }
}

impl From<TVector<Real>> for FXYZ {
    fn from(_v: TVector<Real>) -> Self {
        Self {
            f: None,
            #[cfg(feature = "with-x-axis")]
            x: _v.get_coord(CoordSel::X),
            #[cfg(feature = "with-y-axis")]
            y: _v.get_coord(CoordSel::Y),
            #[cfg(feature = "with-z-axis")]
            z: _v.get_coord(CoordSel::Z),
            //
            #[cfg(feature = "with-a-axis")]
            a: _v.get_coord(CoordSel::A),
            #[cfg(feature = "with-b-axis")]
            b: _v.get_coord(CoordSel::B),
            #[cfg(feature = "with-c-axis")]
            c: _v.get_coord(CoordSel::C),
            //
            #[cfg(feature = "with-i-axis")]
            i: _v.get_coord(CoordSel::I),
            #[cfg(feature = "with-j-axis")]
            j: _v.get_coord(CoordSel::J),
            #[cfg(feature = "with-k-axis")]
            k: _v.get_coord(CoordSel::K),
            //
            #[cfg(feature = "with-u-axis")]
            u: _v.get_coord(CoordSel::U),
            #[cfg(feature = "with-v-axis")]
            v: _v.get_coord(CoordSel::V),
            #[cfg(feature = "with-w-axis")]
            w: _v.get_coord(CoordSel::W),
        }
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for FXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "X_Y_Z_F")
    }
}

#[derive(Clone, Default, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct EFSXYZ {
    pub f: Option<Real>,
    pub s: Option<Real>,
    #[cfg(feature = "with-e-axis")]
    pub e: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    //
    #[cfg(feature = "with-a-axis")]
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl EFSXYZ {
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: None,
            f: None,
            s: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }

    pub fn as_vector(&self) -> TVector<Real> {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            self.e,
            //
            #[cfg(feature = "with-x-axis")]
            self.x,
            #[cfg(feature = "with-y-axis")]
            self.y,
            #[cfg(feature = "with-z-axis")]
            self.z,
            //
            #[cfg(feature = "with-a-axis")]
            self.a,
            #[cfg(feature = "with-b-axis")]
            self.b,
            #[cfg(feature = "with-c-axis")]
            self.c,
            //
            #[cfg(feature = "with-i-axis")]
            self.i,
            #[cfg(feature = "with-j-axis")]
            self.j,
            #[cfg(feature = "with-k-axis")]
            self.k,
            //
            #[cfg(feature = "with-u-axis")]
            self.u,
            #[cfg(feature = "with-v-axis")]
            self.v,
            #[cfg(feature = "with-w-axis")]
            self.w,
        )
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for EFSXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "XYZEFS")
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(test, derive(PartialEq))]
pub struct GCodeCmd {
    /// The gcode sequential number as coming from parser
    pub order_num: u32,
    /// The line number tagged in the gcode by NXX word (if any)
    pub line_tag: Option<u32>,
    /// The gcode variant.
    /// See [GCodeValue]
    pub value: GCodeValue,
}

impl GCodeCmd {
    pub const fn new(num: u32, line: Option<u32>, value: GCodeValue) -> Self {
        Self {
            order_num: num,
            line_tag: line,
            value,
        }
    }
}

impl core::fmt::Display for GCodeCmd {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::write!(
            f,
            "{{ gcode: {}, order_num: {}, line_tag: ",
            self.value.as_ref(),
            self.order_num
        )?;
        match &self.line_tag {
            None => {
                core::write!(f, "None }}")
            }
            Some(ln) => {
                core::write!(f, "{} }}", ln)
            }
        }
    }
}

/// The GCode Variants
//noinspection SpellCheckingInspection
#[derive(Clone, VariantNames, AsRefStr, Default, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub enum GCodeValue {
    /// No Operation
    #[default]
    Nop,

    /// `GRBL` compat status
    #[cfg(feature = "grbl-compat")]
    Status,

    /// `GRBL` compat cmd
    #[cfg(feature = "grbl-compat")]
    GRBLCmd,

    /// List supported G-Codes
    G,

    /// Rapid move
    #[cfg(feature = "with-motion")]
    G0(FXYZ),

    /// Linear move
    #[cfg(feature = "with-motion")]
    G1(EFSXYZ),

    /// Clockwise arc move. The arcs and the splines (G2, G3, G5) need the motion, as G0/G1: without
    /// it they are not implemented, whatever `with-arcs`/`with-beziers` say
    #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
    G2(ARC),

    /// Counter-clockwise arc move
    #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
    G3(ARC),

    /// Cubic Bézier spline move
    #[cfg(all(feature = "with-beziers", feature = "with-motion"))]
    G5(BEZIER),

    /// Dwell (S=seconds, P=milliseconds)
    #[cfg(feature = "with-motion")]
    G4(SP),

    /// Firmware retract (see M207)
    #[cfg(feature = "with-motion")]
    G10,

    /// Firmware recover (see M208)
    #[cfg(feature = "with-motion")]
    G11,

    /// Plane of the arcs: XY (the default)
    #[cfg(feature = "with-motion")]
    G17,

    /// Plane of the arcs: ZX
    #[cfg(feature = "with-motion")]
    G18,

    /// Plane of the arcs: YZ
    #[cfg(feature = "with-motion")]
    G19,

    #[cfg(feature = "with-motion")]
    G21, // Settings

    #[cfg(feature = "with-motion")]
    G22,

    #[cfg(feature = "with-motion")]
    G23, // Retraction

    #[cfg(feature = "with-motion")]
    /// Move to Origin (Home)
    G28(EXYZ),

    /// Detailed Z-Probe
    #[cfg(feature = "with-motion")]
    G29,

    /// Set Z probe head offset
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G29.1")]
    G29_1,

    /// Set Z probe head offset calculated from tool head position
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G29.2")]
    G29_2,

    /// Single Z-Probe at the current position, or at `X Y` (where the probe goes)
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    G30(FXYZ),

    /// Dock Sled
    #[cfg(feature = "with-probe")]
    G31,

    /// Undock Sled
    #[cfg(feature = "with-probe")]
    G32,

    #[strum(serialize = "G38.2")]
    G38_2,

    #[strum(serialize = "G38.3")]
    G38_3,

    #[strum(serialize = "G38.4")]
    G38_4,

    #[strum(serialize = "G38.5")]
    G38_5,

    G80,

    G81,

    #[cfg(feature = "with-probe")]
    G82, // Probing

    /// Set to Absolute Positioning
    #[cfg(feature = "with-motion")]
    G90,

    /// Set to Relative Positioning
    #[cfg(feature = "with-motion")]
    G91,

    /// Set position
    #[cfg(feature = "with-motion")]
    G92(EXYZ),

    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G92.1")]
    G92_1,

    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G92.2")]
    G92_2, // Positioning

    #[cfg(feature = "with-motion")]
    G93,

    #[cfg(feature = "with-motion")]
    G94, // Feed rate

    /// List supported M-Codes
    M,

    M0,

    M1,

    /// Program End
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M2,

    /// Spindle On, Clockwise (S=power [0-255], full power by default)
    ///
    /// In Laser Mode: Laser on at constant power, off during the rapids (`G0`). Queued with the
    /// motion (see `MotionPlanner::schedule_tool_action`)
    M3(S),

    /// Spindle On, Counter-Clockwise (S=power [0-255], full power by default)
    ///
    /// In Laser Mode: Laser on in dynamic power mode: along the motion, the power is scaled by the
    /// speed relative to the programmed `F` (constant energy per unit of length), and the laser is
    /// off while stopped and during the rapids (`G0`). Queued with the motion
    M4(S),

    /// In CNC Mode: Spindle Off
    ///
    /// In Laser Mode: Laser off. Queued with the motion
    M5,

    /// Tool change
    M6,

    /// Mist coolant on. Queued with the motion
    M7,

    /// Flood coolant on. Queued with the motion
    M8,

    /// Coolant off (mist and flood). Queued with the motion
    M9,

    M10,

    M11,

    M13,

    M16, // CNC

    M17,

    #[cfg(feature = "with-motion")]
    M18, // Stepper motors

    /// List SD: (`F"<dir>"` the directory, `L` with the long names). The files of the
    /// subdirectories are listed too, with their path
    #[cfg(feature = "with-sd-card")]
    M20(Option<alloc::string::String>, bool),

    #[cfg(feature = "with-sd-card")]
    M21,

    /// Release SD card
    #[cfg(feature = "with-sd-card")]
    M22,

    /// Select SD file
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M23(Option<alloc::string::String>),

    /// Start/resume SD print
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M24,

    /// Pause SD print
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M25,

    M26,

    /// Report SD print status. `S`=auto-report interval in seconds (0 = off)
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M27(S),

    /// Start writing to an SD file: the next lines of the channel are written to it until M29
    #[cfg(feature = "with-sd-card")]
    M28(Option<alloc::string::String>),

    /// Stop writing to an SD file (only meaningful while writing: see M28)
    #[cfg(feature = "with-sd-card")]
    M29,

    /// Program Stop
    M30,

    M31,

    M32,

    /// The long path of a file or directory (named by its short or long names)
    #[cfg(feature = "with-sd-card")]
    M33(Option<alloc::string::String>),

    M37(S), // Simulation mode (Dry run mode)

    /// Set Print Progress: `P`=percentage, `R`=remaining minutes. Without words: report
    M73(PR),

    /// Soft reset
    M79,

    /// ATX Power ON
    #[cfg(feature = "with-ps-on")]
    M80,

    /// ATX Power OFF
    #[cfg(feature = "with-ps-on")]
    M81,

    /// Set extruder to absolute mode
    #[cfg(feature = "with-motion")]
    M82,

    /// Set extruder to relative mode
    #[cfg(feature = "with-motion")]
    M83,

    /// Disable steppers
    #[cfg(feature = "with-motion")]
    M84,

    /// Set axis steps per world unit
    #[cfg(feature = "with-motion")]
    M92(EXYZ),

    /// Show memory usage
    M100,

    /// Set HotEnd Temperature (`T`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M104(HotEndS),

    /// Get HotEnd and/or HotBed Temperature
    M105,

    /// Fan On (S=power [0-255], P=fan index: 0 the layer fan, 1 the extra fan, D=dynamic power of
    /// the layer fan, 1 on and 0 off). Queued with the motion
    #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
    M106(SPD),

    /// Fan Off (the layer fan). Queued with the motion
    #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
    M107,

    /// Wait for hotEnd temp (`T`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M109(HotEndSR),

    M110(N), // Settings

    /// Debug level
    M111,

    /// Full emergency stop
    M112,

    /// Get current position
    #[cfg(feature = "with-motion")]
    M114,

    /// Get Firmware Version and Capabilities
    M115,

    /// Wait
    M116,

    /// Display message
    M117(Option<alloc::string::String>),

    /// Echo message on host
    M118(Option<alloc::string::String>),

    /// Get Endstop Status
    M119,

    /// Report the micro-step counter (MSCNT, 0-1023) of each Trinamic driver: compared before and
    /// after a motion back to the same place, it tells whether every step reached the driver
    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    M122,

    /// Set servo/probe angle (P=servo index, only 0 supported, S=angle in degrees).
    /// With a BLTouch: S10 deploy, S90 stow, S120 self-test, S160 alarm release
    #[cfg(feature = "with-probe")]
    M280(SP),

    /// Deploy probe
    #[cfg(feature = "with-probe")]
    M401,

    /// Stow probe
    #[cfg(feature = "with-probe")]
    M402,

    M120,

    #[cfg(feature = "with-motion")]
    M121, // Endstops get/set

    /// Set hot-bed temperature
    #[cfg(feature = "with-hot-bed")]
    M140(S),

    /// Wait for hotbed temperature
    #[cfg(feature = "with-hot-bed")]
    M190(SR),

    /// Set the chamber temperature
    #[cfg(feature = "with-chamber")]
    M141(S),

    /// Wait for the chamber temperature
    #[cfg(feature = "with-chamber")]
    M191(SR),

    /// Set the chamber PID constants
    #[cfg(feature = "with-chamber")]
    M309(PID),

    /// Volumetric extrusion (filament diameter, enable, flow limit)
    #[cfg(all(feature = "with-motion", feature = "with-volumetric-extrusion"))]
    M200(DSLT),

    /// Set max acceleration per axis (world units/s²)
    #[cfg(feature = "with-motion")]
    M201(EXYZ),

    M202,

    /// Set max feed rate per axis (world units/s)
    #[cfg(feature = "with-motion")]
    M203(EXYZ),

    /// Set starting acceleration (world units/s²)
    #[cfg(feature = "with-motion")]
    M204(SPRT),

    /// Set Advanced Settings: `X` (or `Y`) is, as in Marlin, the largest instantaneous speed change
    /// (world units/s), applied at the corners between moves (see
    /// `HwiContract::DEFAULT_CORNER_SPEED_CHANGE_PS`; `0` disables it). The jerk of the S-curve
    /// profile (world units/s³) is set with `M800` (per axis, or `J` on every motion axis). Other words
    /// are ignored
    M205(EXYZ),

    /// Set Home Offsets: shifts the coordinate system so that, after homing, the logical
    /// position is the homing point plus the offset (`logical = native + offset`, as Marlin)
    #[cfg(feature = "with-motion")]
    M206(EXYZ),

    /// Set firmware retraction (S=length, F=feed rate, Z=z-hop)
    #[cfg(feature = "with-firmware-retraction")]
    M207(SFZ),

    /// Set firmware recover (S=extra length, F=feed rate)
    #[cfg(feature = "with-firmware-retraction")]
    M208(SFZ),

    M209,

    M210,

    /// Software endstops: `S1`/`S0` enables/disables clipping the moves to the travel of the
    /// axes. Always reports the state and the bounds (Marlin format)
    M211(S),

    M212,

    /// Tool offset: only on an FDM machine with a laser or a spindle (see below)
    #[cfg(not(laser_spindle_tool))]
    M218, // Settings

    /// Feed rate percentage: set (`S`), back up (`B`), restore (`R`) or report it
    M220(SBR),

    /// Flow percentage of the extruder (`T`): set (`S`) or report it
    M221(ST),

    #[cfg(feature = "with-motion")]
    M290, // Babystepping

    /// Set hot-end PID constants (`E`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M301(HotEndPID),

    /// Cold extrusion (S=min temperature, P1=allow cold extrusion)
    #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
    M302(SP),

    /// PID autotune
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    M303(ESC),

    /// Set hot-bed PID constants
    #[cfg(feature = "with-hot-bed")]
    M304(PID),

    M305,

    M350,

    M360, // Settings

    /// Wait for moves and finish
    #[cfg(feature = "with-motion")]
    M400,

    /// Select the extruder (`T<n>`, 0 to `NUM_EXTRUDERS` - 1): its E motor extrudes from now on,
    /// once the queued moves end. With one extruder, `T0` only
    #[cfg(feature = "with-e-axis")]
    T(u8),

    M404,

    M407, // Settings

    /// Quick stop: discard the queued moves
    #[cfg(feature = "with-motion")]
    M410,

    #[cfg(feature = "with-motion")]
    M422, // Probe point

    M450,

    M451,

    M452,

    M453, // Modes

    /// Store the settings in the EEPROM
    #[cfg(feature = "with-eeprom")]
    M500,

    /// Restore the settings from the EEPROM
    #[cfg(feature = "with-eeprom")]
    M501,

    /// Restore Default Settings
    M502,

    /// Report Current Settings
    M503(S),

    /// Motion execution metrics (feature `motion-metrics`). `S0` resets them. Also the S-curve jerk
    /// (world units/s³): `J` sets it on every motion axis, the axis words (`E X Y Z...`) on each one
    /// (after `J`). Without `S` nor jerk words it reports the metrics
    #[cfg(feature = "with-motion")]
    M800(SJ),

    /// On-target benchmarks of the motion hot paths (feature `mcu-bench`)
    #[cfg(feature = "with-motion")]
    M801,

    /// Thermistor readings (diagnostic): per heater, the resistance the ADC measures (Ohms), the
    /// temperature it gives, and the model (nominal resistance at 25 °C, beta, pull-up). An open
    /// thermistor reads a huge resistance, a short one close to 0
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    M802,

    M504,

    M505, // EEProm/State

    M510,

    M511,

    M512,

    M513, // Password and locking

    /// Abort SD printing
    #[cfg(feature = "with-sd-card")]
    M524,

    M555,

    M563,

    /// Pressure advance as RepRapFirmware and Prusa (`S` seconds, as `M900 K`; accepted, without
    /// effect: see the `with-pressure-advance` feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-pressure-advance")))]
    M572,

    /// Pressure advance as RepRapFirmware and Prusa: set (`S`, seconds, the `K` of `M900`) or
    /// report it
    #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
    M572(DS),

    /// Set (`X Y Z`) or report the probe offset (the probe position relative to the nozzle)
    #[cfg(feature = "with-motion")]
    M851(EXYZ),

    /// Set (`X Y Z`) or report the laser/spindle tool offset: its tip relative to the nozzle tip
    /// (`T`, optional, its tool index), on an FDM machine with a laser or a spindle
    #[cfg(laser_spindle_tool)]
    M218(TXYZ),

    /// Report the status of position encoder modules.
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "M862.1")]
    M862_1,

    /// Perform an axis continuity test for position encoder modules.
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "M862.2")]
    M862_2,

    /// Perform steps-per-mm calibration for position encoder modules.
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "M862.3")]
    M862_3,

    /// Bed leveling: apply the mesh or not (`S`), its fade height (`Z`), report it (`V`)
    #[cfg(feature = "with-mesh-leveling")]
    M420(SVZ),

    /// Set Lineal Advance Factor (accepted, without effect: see the `with-pressure-advance`
    /// feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-pressure-advance")))]
    M900,

    /// Pressure advance (Marlin's linear advance) factor: set (`K`) or report it
    #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
    M900(KT),

    /// Input shaping: set (`F`, `D`, `T` of the axes `X`/`Y`, both by default) or report it
    #[cfg(all(feature = "with-motion", feature = "with-input-shaping"))]
    M593(DFTXY),

    /// Set motor current (accepted, without effect: the drivers of the board are not configurable,
    /// see the `with-trinamic` feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-trinamic")))]
    M907,

    /// Set (`X Y Z E`, mA RMS, as Prusa's firmware) or report the run current of the Trinamic
    /// drivers
    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    M907(EXYZ),

    M929, // Logging

    /// Clear the alarm state after a fault (thermal or emergency stop)
    M999,
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for GCodeCmd {
    fn format(&self, fmt: defmt::Formatter) {
        let gcode_name: &str = self.value.as_ref();
        defmt::write!(fmt, "{}", gcode_name)
    }
}
