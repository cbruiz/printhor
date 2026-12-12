//! The machine the firmware drives: its **purpose** (what it does: FDM printing, milling, laser
//! engraving, walking) and its **kinematics** (how the motors move the tool). The studio asks for
//! them right after the board. The purpose picks the board profile and adds the features it needs;
//! the kinematics adds its feature.
//!
//! Also the geometry of the machine as the schematic draws it ([MachineGeometry]): the world
//! volume, the origin, the end-stops and the probe offset of a resolved build.

use serde::{Deserialize, Serialize};

use crate::catalog::{Board, Catalog, FIRMWARE_CRATE, Maturity, Profile};
use crate::features::{self, ResolvedFeatures};
use crate::spec::{BuildSpec, ResolvedSpec};

/// What the machine does
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum Purpose {
    /// A filament (FDM) 3D printer: extruder, hot-end, heated bed, layer fan
    Fdm,
    /// A CNC mill or router: spindle on the tool output (M3/M4/M5) and coolant (M7/M8/M9)
    Cnc,
    /// A laser engraver or cutter: the laser on the tool output (M3 constant, M4 dynamic power)
    Laser,
    /// A walking robot with anthropomorphic legs
    Robot,
    /// An articulated robot arm (incomplete)
    RobotArm,
}

/// The features every motion machine with stepper motors on X, Y, Z needs
pub const STEPPER_MOTION: [&str; 5] = ["with-motion", "with-motion-stepper", "with-x-axis", "with-y-axis", "with-z-axis"];

impl Purpose {
    pub const ALL: [Purpose; 5] = [Purpose::Fdm, Purpose::Laser, Purpose::Cnc, Purpose::RobotArm, Purpose::Robot];

    /// Stable identifier (routes, saved configurations)
    pub fn id(&self) -> &'static str {
        match self {
            Purpose::Fdm => "fdm",
            Purpose::Cnc => "cnc",
            Purpose::Laser => "laser",
            Purpose::Robot => "robot",
            Purpose::RobotArm => "robot-arm",
        }
    }

    pub fn from_id(id: &str) -> Option<Purpose> {
        Purpose::ALL.into_iter().find(|p| p.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Purpose::Fdm => crate::t!("FDM 3D printer"),
            Purpose::Cnc => crate::t!("CNC mill / router"),
            Purpose::Laser => crate::t!("Laser engraver"),
            Purpose::Robot => crate::t!("Robot"),
            Purpose::RobotArm => crate::t!("Articulated robot arm"),
        }
    }

    pub fn description(&self) -> String {
        match self {
            Purpose::Fdm => crate::t!("Melts filament through a heated nozzle, layer by layer: extruder (E axis), hot-end, heated bed and layer fan."),
            Purpose::Cnc => crate::t!("Cuts material with a spindle driven by the tool output (M3/M4/M5, speed with S), with the coolant output (M7/M8/M9)."),
            Purpose::Laser => crate::t!("Burns or cuts with a laser on the tool output: M3 constant power, M4 power following the speed (no burn at the corners)."),
            Purpose::Robot => crate::t!("A quadruped robot: four anthropomorphic legs of three joints each, driven as servos over I2C."),
            Purpose::RobotArm => crate::t!(
                "An articulated arm: rotary joints driven by stepper motors, the tool at its end. Incomplete: printhor's \
                 anthropomorphic kinematics is the one of the robot legs (three joints), not a full arm yet."
            ),
        }
    }

    /// How mature printhor is for this kind of machine (`None`: not assessed yet)
    pub fn maturity(&self) -> Option<Maturity> {
        match self {
            Purpose::Fdm => Some(Maturity::Functional),
            Purpose::Laser => Some(Maturity::Testing),
            Purpose::Cnc | Purpose::Robot | Purpose::RobotArm => None,
        }
    }

    /// Whether printhor implements it only partly (said on its card)
    pub fn incomplete(&self) -> bool {
        matches!(self, Purpose::RobotArm)
    }

    /// The features the purpose cannot do without (read-only while it is chosen)
    pub fn required(&self) -> Vec<&'static str> {
        let mut out: Vec<&'static str> = match self {
            Purpose::Robot => vec!["with-motion"],
            _ => STEPPER_MOTION.to_vec(),
        };
        out.extend(self.specific_required());
        out
    }

    /// The required features that tell this purpose apart (not the motion every machine has)
    fn specific_required(&self) -> &'static [&'static str] {
        match self {
            Purpose::Fdm => &["with-e-axis", "with-hot-end"],
            Purpose::Cnc | Purpose::Laser => &["with-laser-or-spindle"],
            // The legs: servos over I2C, driven by the motion broadcast; three joints per leg
            Purpose::Robot => &[
                "with-i2c",
                "with-motion-broadcast",
                "with-x-axis",
                "with-y-axis",
                "with-z-axis",
                "with-a-axis",
                "with-b-axis",
                "with-c-axis",
                "with-i-axis",
                "with-j-axis",
                "with-k-axis",
                "with-u-axis",
                "with-v-axis",
                "with-w-axis",
            ],
            Purpose::RobotArm => &[],
        }
    }

    /// The features the purpose switches on by default (they can be switched off), on the boards
    /// that implement and build them: the chaining, the power supply control, the probe, the homing
    /// and its end-stops on every one; the arcs on every machine but the robots; the Trinamic
    /// drivers on every purpose with steppers; the EEPROM settings on the FDM, the CNC and the laser;
    /// Marlin compatibility (hosts and displays) on the FDM and the CNC; the print jobs from the SD
    /// card on the FDM, the CNC and the laser (the SD card brings SPI and the SD over SPI; a board
    /// without them goes without SPI too); the pressure advance, the input shaping, the volumetric
    /// extrusion and the firmware retraction on the FDM
    pub fn defaults(&self) -> &'static [&'static str] {
        match self {
            Purpose::Fdm => &[
                "with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops",
                "with-hot-bed", "with-fan-layer", "marlin-compat",
                "with-print-job", "with-sd-card",
                "with-arcs", "with-trinamic", "with-eeprom",
                "with-pressure-advance", "with-input-shaping", "with-volumetric-extrusion",
                "with-firmware-retraction",
            ],
            Purpose::Cnc => &[
                "with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops",
                "with-coolant", "marlin-compat",
                "with-print-job", "with-sd-card",
                "with-arcs", "with-trinamic", "with-eeprom",
            ],
            Purpose::Laser => &[
                "with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops",
                "with-print-job", "with-sd-card",
                "with-arcs", "with-trinamic", "with-eeprom",
            ],
            // The arm: steppers (the Trinamic drivers); the legs of the robot: servos
            Purpose::RobotArm => &["with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops", "with-trinamic"],
            Purpose::Robot => &["with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops"],
        }
    }

    /// The features of the purpose: required, then by default
    pub fn features(&self) -> Vec<&'static str> {
        let mut out = self.required();
        out.extend(self.defaults().iter().copied());
        out
    }

    /// The features that belong to this purpose only (the others drop them: a laser does not want
    /// the heaters)
    pub fn specific(&self) -> Vec<&'static str> {
        let mut out: Vec<&'static str> = self.specific_required().to_vec();
        out.extend(self.defaults().iter().copied());
        out.retain(|f| !STEPPER_MOTION.contains(f));
        out
    }

    /// The kinematics that make sense for the purpose, the usual one first
    pub fn kinematics(&self) -> &'static [Kinematics] {
        match self {
            Purpose::Fdm => &[Kinematics::Cartesian, Kinematics::CoreXy, Kinematics::Delta],
            Purpose::Cnc | Purpose::Laser => &[Kinematics::Cartesian, Kinematics::CoreXy],
            Purpose::Robot | Purpose::RobotArm => &[Kinematics::Anthropomorphic],
        }
    }

    /// Every feature some purpose adds (they are replaced when the purpose changes)
    /// The features specific to some purpose ([Purpose::specific])
    pub fn all_features() -> impl Iterator<Item = &'static str> {
        Purpose::ALL.into_iter().flat_map(|p| p.specific())
    }

    /// The purpose a resolved feature set looks like (configurations saved before the purpose
    /// existed): `None` when nothing tells
    pub fn infer(resolved: &ResolvedFeatures) -> Option<Purpose> {
        let has = |f: &str| resolved.has(FIRMWARE_CRATE, f);
        if has("with-motion-anthropomorphic-kinematics") && has("with-motion-broadcast") {
            Some(Purpose::Robot)
        } else if has("with-motion-anthropomorphic-kinematics") {
            Some(Purpose::RobotArm)
        } else if has("with-hot-end") {
            Some(Purpose::Fdm)
        } else if has("with-laser-or-spindle") && has("with-coolant") {
            Some(Purpose::Cnc)
        } else if has("with-laser-or-spindle") {
            Some(Purpose::Laser)
        } else {
            None
        }
    }
}

/// How the motors move the tool. printhor picks one at build time by feature: anthropomorphic,
/// else Core-XY, else delta, else Cartesian (the default, no feature)
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum Kinematics {
    Cartesian,
    CoreXy,
    Delta,
    Anthropomorphic,
}

impl Kinematics {
    pub const ALL: [Kinematics; 4] =
        [Kinematics::Cartesian, Kinematics::CoreXy, Kinematics::Delta, Kinematics::Anthropomorphic];

    pub fn id(&self) -> &'static str {
        match self {
            Kinematics::Cartesian => "cartesian",
            Kinematics::CoreXy => "core-xy",
            Kinematics::Delta => "delta",
            Kinematics::Anthropomorphic => "anthropomorphic",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Kinematics::Cartesian => crate::t!("Cartesian"),
            Kinematics::CoreXy => crate::t!("Core-XY"),
            Kinematics::Delta => crate::t!("Delta"),
            Kinematics::Anthropomorphic => crate::t!("Anthropomorphic legs"),
        }
    }

    pub fn description(&self) -> String {
        match self {
            Kinematics::Cartesian => crate::t!("One motor per axis: X, Y and Z move independently (Ender-3, Prusa i3, most routers and lasers)."),
            Kinematics::CoreXy => crate::t!("Two fixed motors move the head in X and Y together through crossed belts: light and fast (Voron, Bambu, Ratrig). A pure X or Y move runs both motors."),
            Kinematics::Delta => crate::t!("Three vertical towers carry the effector on parallel arms over a round bed."),
            Kinematics::Anthropomorphic => crate::t!("Each leg is a 3-joint arm (hip, thigh, knee): the coordinates are solved per leg (inverse kinematics)."),
        }
    }

    /// The feature selecting it. The Cartesian one is printhor's default, but the studio always
    /// sets the kinematics explicitly
    pub fn feature(&self) -> Option<&'static str> {
        match self {
            Kinematics::Cartesian => Some("with-motion-cartessian-kinematics"),
            Kinematics::CoreXy => Some("with-motion-core-xy-kinematics"),
            Kinematics::Delta => Some("with-motion-delta-kinematics"),
            Kinematics::Anthropomorphic => Some("with-motion-anthropomorphic-kinematics"),
        }
    }

    /// Maturity of its implementation in printhor
    pub fn maturity(&self) -> Maturity {
        match self {
            Kinematics::Cartesian => Maturity::Functional,
            Kinematics::CoreXy => Maturity::Testing,
            // printhor-hwa-common/src/kinematics/delta.rs: "Delta Kinematics transformation (TODO)"
            Kinematics::Delta => Maturity::Todo,
            Kinematics::Anthropomorphic => Maturity::Incubation,
        }
    }

    /// The kinematics a feature set compiles (the `cfg_if!` order of printhor-hwa-common)
    pub fn of(resolved: &ResolvedFeatures) -> Kinematics {
        let has = |f: &str| resolved.has(FIRMWARE_CRATE, f);
        if has("with-motion-anthropomorphic-kinematics") {
            Kinematics::Anthropomorphic
        } else if has("with-motion-core-xy-kinematics") {
            Kinematics::CoreXy
        } else if has("with-motion-delta-kinematics") {
            Kinematics::Delta
        } else {
            Kinematics::Cartesian
        }
    }

    /// Every kinematics feature
    pub fn all_features() -> impl Iterator<Item = &'static str> {
        Kinematics::ALL.into_iter().filter_map(|k| k.feature())
    }
}

/// The numeric precision of the motion math. printhor-hwa-common compiles the highest one enabled
/// (128-bit fixed point > f64 > 64-bit fixed point > f32 with Qfplib-M0 > f32), so a profile's f32
/// can be raised by adding a higher one, never lowered. Declared lowest first: the order is that
/// precedence
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum Precision {
    F32,
    /// f32 with the float routines of Qfplib-M0 (a Cortex-M0/M0+ only)
    F32Qfplib,
    FixedI64,
    F64,
    Fixed128,
}

impl Precision {
    /// Lowest first
    pub const ALL: [Precision; 5] =
        [Precision::F32, Precision::F32Qfplib, Precision::FixedI64, Precision::F64, Precision::Fixed128];

    pub fn feature(&self) -> &'static str {
        match self {
            Precision::F32 => "float-point-f32-impl",
            Precision::F32Qfplib => "float-point-f32-qfplib-impl",
            Precision::FixedI64 => "fixed-point-i64-impl",
            Precision::F64 => "float-point-f64-impl",
            Precision::Fixed128 => "fixed-point-128-impl",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Precision::F32 => crate::t!("32-bit float"),
            Precision::F32Qfplib => crate::t!("32-bit float, Qfplib-M0"),
            Precision::FixedI64 => crate::t!("64-bit fixed point"),
            Precision::F64 => crate::t!("64-bit float"),
            Precision::Fixed128 => crate::t!("128-bit fixed point"),
        }
    }

    pub fn description(&self) -> String {
        match self {
            Precision::F32 => crate::t!("Single precision: in hardware on a Cortex-M4F, emulated on a Cortex-M0+. The usual choice."),
            Precision::F32Qfplib => crate::t!("Single precision on a Cortex-M0/M0+, with the hand-written routines of Qfplib-M0 instead of the compiler's: the same arithmetic results (but no NaN and no denormals), division, square root and functions several times faster by its author's figures. Qfplib is licensed under the GPL v2: so is a firmware built with it."),
            Precision::FixedI64 => crate::t!("Q31.32 on 64-bit integers, no FPU involved: a resolution of 2.3·10⁻¹⁰ over ±2.1·10⁹, the same results on every board. Its products and quotients take 128-bit intermediates, in software on these MCUs."),
            Precision::F64 => crate::t!("Double precision: more headroom for long moves and small steps. Emulated in software on every board here (the M4F FPU is single precision): bigger and slower."),
            Precision::Fixed128 => crate::t!("Exact decimal arithmetic (rust_decimal), no FPU involved: the most robust numerically, the biggest and the slowest."),
        }
    }

    /// Whether it builds for the board's core: Qfplib-M0 is written for the ARMv6-M (Cortex-M0/M0+)
    /// and the ARMv8-M Baseline (Cortex-M23)
    pub fn runs_on(&self, board: &Board) -> bool {
        match self {
            Precision::F32Qfplib => board.target.starts_with("thumbv6m") || board.target.starts_with("thumbv8m.base"),
            _ => true,
        }
    }

    /// Under the GPL v2 (Qfplib-M0): a firmware built with it is GPL v2 as a whole
    pub fn gpl(&self) -> bool {
        matches!(self, Precision::F32Qfplib)
    }

    /// Emulated floating point or wide decimals: too slow and too big for a microcontroller without
    /// double precision in hardware (the 64-bit fixed point is integer arithmetic)
    pub fn demanding(&self) -> bool {
        matches!(self, Precision::F64 | Precision::Fixed128)
    }

    /// The precision a feature set compiles (`None`: no precision feature, the build fails)
    pub fn of(resolved: &ResolvedFeatures) -> Option<Precision> {
        Precision::ALL.into_iter().rev().find(|p| resolved.has(FIRMWARE_CRATE, p.feature()))
    }

    pub fn all_features() -> impl Iterator<Item = &'static str> {
        Precision::ALL.into_iter().map(|p| p.feature())
    }
}

/// The lowest precision a specification can have: the one its profile compiles. With fine-grained
/// features (the board has its own), the precision of the profile is one more feature that can be
/// switched off: no floor
pub fn precision_floor(catalog: &Catalog, spec: &BuildSpec) -> Option<Precision> {
    let board = catalog.board(&spec.board)?;
    if !board.board_features.is_empty() {
        return None;
    }
    let profile = board.profile(&spec.profile)?;
    Precision::of(&resolve(catalog, &profile.features)?)
}

/// How well a board supports a choice
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Support {
    /// A profile of the board is made for it (tested)
    Profile,
    /// Through these extra features, which the board crate implements but no profile of the
    /// board uses: it builds, but nobody tested it on this board
    Features(Vec<String>),
    /// The board crate lacks these features
    Unsupported(Vec<String>),
}

impl Support {
    pub fn is_supported(&self) -> bool {
        !matches!(self, Support::Unsupported(_))
    }
}

fn resolve(catalog: &Catalog, features: &[String]) -> Option<ResolvedFeatures> {
    features::resolve(&catalog.crates, FIRMWARE_CRATE, features).ok()
}

/// The firmware features that adding `extra` to `base` enables in the firmware crate but not in
/// the board crate, although the board crate declares them: what the board does not implement
fn missing_in_board(catalog: &Catalog, board: &Board, base: &[String], extra: &[&str]) -> Vec<String> {
    let Some(before) = resolve(catalog, base) else { return extra.iter().map(|s| s.to_string()).collect() };
    let mut all = base.to_vec();
    all.extend(extra.iter().map(|s| s.to_string()));
    let Some(after) = resolve(catalog, &all) else { return extra.iter().map(|s| s.to_string()).collect() };
    let declared = catalog.crates.get(&board.crate_name).map(|c| &c.features);
    after
        .of(FIRMWARE_CRATE)
        .iter()
        .filter(|f| !before.has(FIRMWARE_CRATE, f))
        .filter(|f| declared.is_some_and(|d| d.contains_key(*f)))
        .filter(|f| !after.has(&board.crate_name, f))
        .cloned()
        .collect()
}

/// The conflicting pairs of features (`Feature::conflicts`) a feature set enables, as text
fn conflicts(catalog: &Catalog, features: &[String]) -> Vec<String> {
    let Some(resolved) = resolve(catalog, features) else { return vec![] };
    let mut out = Vec::new();
    for feature in &catalog.features {
        if !resolved.has(FIRMWARE_CRATE, &feature.name) {
            continue;
        }
        for other in &feature.conflicts {
            if resolved.has(FIRMWARE_CRATE, other) && feature.name < *other {
                out.push(format!("{} conflicts with {}", feature.name, other));
            }
        }
    }
    out
}

/// The profile of a board best suited to a purpose: the one providing most of its features, then
/// the one with fewest features of the other purposes (a laser does not want the heaters)
pub fn profile_for<'a>(catalog: &Catalog, board: &'a Board, purpose: Purpose) -> &'a Profile {
    let score = |profile: &Profile| {
        let Some(resolved) = resolve(catalog, &profile.features) else { return (0, usize::MAX) };
        let provided = purpose.features().iter().filter(|f| resolved.has(FIRMWARE_CRATE, f)).count();
        let foreign = Purpose::all_features()
            .filter(|f| !purpose.features().contains(f))
            .filter(|f| resolved.has(FIRMWARE_CRATE, f))
            .count();
        (provided, foreign)
    };
    // The first of the best ones (most provided, then fewest foreign)
    let mut best = &board.profiles[0];
    let mut best_score = score(best);
    for profile in &board.profiles[1..] {
        let (provided, foreign) = score(profile);
        if provided > best_score.0 || (provided == best_score.0 && foreign < best_score.1) {
            best = profile;
            best_score = (provided, foreign);
        }
    }
    best
}

/// The fine-grained features of a profile a purpose switches off: the ones of the other purposes
/// (the E axis and the heaters for a laser) and the ones that conflict with what the purpose
/// requires (the arcs, with the I and J axes of the robot legs)
pub fn purpose_removed_features(catalog: &Catalog, board: &Board, profile: &Profile, purpose: Purpose) -> Vec<String> {
    if board.board_features.is_empty() {
        return Vec::new();
    }
    let own = purpose.features();
    let required = purpose.required();
    crate::spec::profile_features(catalog, board, profile)
        .into_iter()
        .filter(|f| {
            let foreign = Purpose::all_features().any(|p| p == f) && !own.contains(&f.as_str());
            let clashes = catalog.feature(f).is_some_and(|x| x.conflicts.iter().any(|c| required.contains(&c.as_str())));
            foreign || clashes
        })
        .collect()
}

/// The features a purpose adds on top of the fine-grained features of its profile
pub fn purpose_extra_features(catalog: &Catalog, board: &Board, purpose: Purpose) -> Vec<String> {
    let profile = profile_for(catalog, board, purpose);
    let base = purpose_base(catalog, board, profile, purpose);
    let resolved = resolve(catalog, &base);
    purpose
        .features()
        .iter()
        .filter(|f| !resolved.as_ref().is_some_and(|r| r.has(FIRMWARE_CRATE, f)))
        // A default the board does not implement, or that does not build on it, is left out (the
        // layer fan of an F410RB)
        .filter(|f| {
            // A default the board excludes with a required feature, or skips for this purpose
            let excluded = board.conflict_of(f).any(|(other, _)| purpose.required().contains(&other));
            let skipped = board
                .skip_defaults
                .iter()
                .any(|s| s.feature == **f && (s.purposes.is_empty() || s.purposes.iter().any(|p| p == purpose.id())));
            purpose.required().contains(f)
                || (!excluded && !skipped && !board.broken_features.contains_key(**f)
                    && board_implements(catalog, board, f)
                    // Nor what it brings (the SD card brings the SD over SPI; the print jobs, an SD
                    // card the board may not build)
                    && missing_in_board(catalog, board, &base, &[f]).is_empty()
                    && !brings_broken(catalog, board, &base, f))
        })
        .map(|f| f.to_string())
        .collect()
}

/// Whether a feature turns on (itself or through the ones it requires) a feature that does not
/// build on the board
fn brings_broken(catalog: &Catalog, board: &Board, base: &[String], feature: &str) -> bool {
    let mut all = base.to_vec();
    all.push(feature.to_string());
    resolve(catalog, &all).is_some_and(|r| board.broken_features.keys().any(|b| r.has(FIRMWARE_CRATE, b)))
        && !resolve(catalog, base).is_some_and(|r| board.broken_features.keys().any(|b| r.has(FIRMWARE_CRATE, b)))
}

/// Whether the board crate implements a firmware feature: the ones the firmware forwards to the board
/// crates (`printhor-hwi_x?/with-probe`) need the board crate to declare them; the others (the
/// chaining, Marlin compatibility) are the firmware's own
pub fn board_implements(catalog: &Catalog, board: &Board, feature: &str) -> bool {
    let forwarded = catalog
        .crates
        .get(FIRMWARE_CRATE)
        .and_then(|c| c.features.get(feature))
        .is_some_and(|deps| deps.iter().any(|d| d.starts_with("printhor-hwi_")));
    !forwarded || catalog.crates.get(&board.crate_name).is_some_and(|c| c.features.contains_key(feature))
}

/// The features of a board and its profile for a purpose, before the purpose adds its own: the
/// board features and the fine-grained ones of the profile it keeps (older catalogs: the profile)
fn purpose_base(catalog: &Catalog, board: &Board, profile: &Profile, purpose: Purpose) -> Vec<String> {
    if board.board_features.is_empty() {
        return profile.features.clone();
    }
    let removed = purpose_removed_features(catalog, board, profile, purpose);
    let mut base = board.board_features.clone();
    base.extend(crate::spec::profile_features(catalog, board, profile).into_iter().filter(|f| !removed.contains(f)));
    base
}

/// How a board supports a purpose
pub fn purpose_support(catalog: &Catalog, board: &Board, purpose: Purpose) -> Support {
    let profile = profile_for(catalog, board, purpose);
    let base = purpose_base(catalog, board, profile, purpose);
    let extra = purpose_extra_features(catalog, board, purpose);
    let extra_refs: Vec<&str> = extra.iter().map(|s| s.as_str()).collect();
    let mut missing = missing_in_board(catalog, board, &base, &extra_refs);
    missing.retain(|f| !board.broken_features.contains_key(f));
    missing.extend(extra.iter().filter(|f| board.broken_features.contains_key(*f)).cloned());
    if !missing.is_empty() {
        return Support::Unsupported(missing);
    }
    let mut all = base.clone();
    all.extend(extra.iter().cloned());
    // Older catalogs: the profile features stay (cargo features only add), they must not clash
    if board.board_features.is_empty() {
        let clashes = conflicts(catalog, &all);
        if !clashes.is_empty() {
            return Support::Unsupported(clashes);
        }
    }
    // At least one kinematics of the purpose must work too (a robot needs its legs)
    if !purpose.kinematics().iter().any(|k| kinematics_support_on(catalog, board, profile, &all, *k).is_supported()) {
        return Support::Unsupported(purpose.kinematics().iter().filter_map(|k| k.feature()).map(String::from).collect());
    }
    // Fine-grained boards: every purpose is the board feature plus its own features, there is no
    // purpose profile to compare with (how tested it is: the maturity of the board and the purpose)
    if !board.board_features.is_empty() {
        return Support::Profile;
    }
    // Older catalogs: tested when the profile has what the purpose requires (a default it adds, the
    // layer fan, is only a choice)
    let required = purpose.required();
    let extra_required: Vec<String> = extra.into_iter().filter(|f| required.contains(&f.as_str())).collect();
    if extra_required.is_empty() { Support::Profile } else { Support::Features(extra_required) }
}

fn kinematics_support_on(catalog: &Catalog, board: &Board, profile: &Profile, base: &[String], kinematics: Kinematics) -> Support {
    let base: Vec<String> = base.iter().filter(|f| !Kinematics::all_features().any(|k| k == f.as_str())).cloned().collect();
    let extra: Vec<&str> = kinematics.feature().into_iter().collect();
    let mut all = base.clone();
    all.extend(extra.iter().map(|s| s.to_string()));
    let Some(resolved) = resolve(catalog, &all) else {
        return Support::Unsupported(extra.iter().map(|s| s.to_string()).collect());
    };
    // Another kinematics compiled by the features left (older catalogs: the profile's)
    if Kinematics::of(&resolved) != kinematics {
        return Support::Unsupported(vec![crate::t!("the profile compiles {kinematics}", kinematics = Kinematics::of(&resolved).label())]);
    }
    let missing = missing_in_board(catalog, board, &base, &extra);
    if !missing.is_empty() {
        return Support::Unsupported(missing);
    }
    // Declared by the board crate, but it does not build there (the robot on the SKR Pico)
    if let Some(f) = extra.iter().find(|f| board.broken_features.contains_key(**f)) {
        return Support::Unsupported(vec![f.to_string()]);
    }
    if board.board_features.is_empty() {
        let clashes = conflicts(catalog, &all);
        if !clashes.is_empty() {
            return Support::Unsupported(clashes);
        }
    }
    // A profile made for it: the kinematics its features compile
    let profile_kinematics = resolve(catalog, &profile.features).map(|r| Kinematics::of(&r));
    match kinematics.feature() {
        Some(f) if profile_kinematics != Some(kinematics) => Support::Features(vec![f.to_string()]),
        _ => Support::Profile,
    }
}

/// How the board of a specification supports a kinematics, with the features of the
/// specification (its kinematics features left out)
pub fn kinematics_support(catalog: &Catalog, spec: &BuildSpec, kinematics: Kinematics) -> Support {
    let Some(board) = catalog.board(&spec.board) else { return Support::Unsupported(vec![]) };
    let Some(profile) = board.profile(&spec.profile) else { return Support::Unsupported(vec![]) };
    let base = match spec.resolve(catalog) {
        Ok(r) => r.requested,
        Err(_) => return Support::Unsupported(vec![]),
    };
    kinematics_support_on(catalog, board, profile, &base, kinematics)
}

impl BuildSpec {
    /// Sets the purpose: picks the profile made for it, switches off the features of its profile
    /// that belong to other purposes or clash with this one, replaces the features of the previous
    /// purpose with the ones it needs, and falls back to its usual kinematics when the current one
    /// does not fit it. The other extra features and the overrides are kept
    pub fn set_purpose(&mut self, catalog: &Catalog, purpose: Purpose) {
        let Some(board) = catalog.board(&self.board) else { return };
        let profile = profile_for(catalog, board, purpose);
        self.profile = profile.id.clone();
        let current_kinematics = self.resolve(catalog).ok().map(|r| Kinematics::of(&r.features));
        self.extra_features.retain(|f| !Purpose::all_features().any(|p| p == f.as_str()));
        // Added features that clash with what the purpose requires go too (the arcs of a robot)
        let required = purpose.required();
        self.extra_features
            .retain(|f| !catalog.feature(f).is_some_and(|x| x.conflicts.iter().any(|c| required.contains(&c.as_str()))));
        self.removed_features = purpose_removed_features(catalog, board, profile, purpose);
        for feature in purpose_extra_features(catalog, board, purpose) {
            if !self.extra_features.contains(&feature) {
                self.extra_features.push(feature);
            }
        }
        self.purpose = Some(purpose);
        let kinematics = match current_kinematics {
            Some(k) if purpose.kinematics().contains(&k) => k,
            _ => purpose.kinematics()[0],
        };
        self.set_kinematics(catalog, kinematics);
    }

    /// Sets the kinematics: replaces the kinematics features among the extra ones (always explicit
    /// with fine-grained features, the Cartesian one included; older catalogs: none when the
    /// profile compiles it already)
    pub fn set_kinematics(&mut self, catalog: &Catalog, kinematics: Kinematics) {
        self.extra_features.retain(|f| !Kinematics::all_features().any(|k| k == f.as_str()));
        if let Some(feature) = kinematics.feature() {
            let fine = catalog.board(&self.board).is_some_and(|b| !b.board_features.is_empty());
            let compiled = !fine && self.resolve(catalog).ok().is_some_and(|r| Kinematics::of(&r.features) == kinematics);
            if !compiled {
                self.extra_features.push(feature.to_string());
            }
        }
    }

    /// Sets the numeric precision: the one feature of the precision group (the profile's switched
    /// off when another one is chosen). Older catalogs: a precision below the one of the profile
    /// cannot be set (cargo features only add): no-op
    pub fn set_precision(&mut self, catalog: &Catalog, precision: Precision) {
        if precision_floor(catalog, self).is_some_and(|floor| precision < floor) {
            return;
        }
        let Ok(resolved) = self.resolve(catalog) else { return };
        let fine = resolved.fine_grained();
        let defaults = resolved.defaults.clone();
        self.extra_features.retain(|f| !Precision::all_features().any(|p| p == f.as_str()));
        if fine {
            self.removed_features.retain(|f| !Precision::all_features().any(|p| p == f.as_str()));
            for p in Precision::all_features().filter(|p| *p != precision.feature()) {
                if defaults.iter().any(|d| d == p) {
                    self.removed_features.push(p.to_string());
                }
            }
            if !defaults.iter().any(|d| d == precision.feature()) {
                self.extra_features.push(precision.feature().to_string());
            }
        } else {
            let compiled = self.resolve(catalog).ok().and_then(|r| Precision::of(&r.features));
            if compiled != Some(precision) {
                self.extra_features.push(precision.feature().to_string());
            }
        }
    }

    /// Adapts a configuration to a catalog whose profiles changed (a profile renamed or removed from
    /// `printhor/Cargo.toml`): the profile made for its purpose (else the board's first one), with
    /// the purpose set again; its kinematics, the added features and the parameters are kept.
    /// `true` when it changed something. An unknown board is left as it is (nothing to adapt to)
    pub fn adapt_to(&mut self, catalog: &Catalog) -> bool {
        let Some(board) = catalog.board(&self.board) else { return false };
        // The features of the bus of the SD card of the other boards (a configuration saved before
        // the board had its own: `with-spi` on the SDIO of the MKS Robin Nano V1.2)
        let other_bus: &[&str] = match board.sd_card_bus {
            crate::catalog::SdCardBus::Spi => &["with-sdio", "sd-card-uses-sdio"],
            crate::catalog::SdCardBus::Sdio => &["with-spi", "sd-card-uses-spi"],
        };
        let before = self.extra_features.len() + self.removed_features.len();
        self.extra_features.retain(|f| !other_bus.contains(&f.as_str()));
        self.removed_features.retain(|f| !other_bus.contains(&f.as_str()));
        let bus_changed = self.extra_features.len() + self.removed_features.len() != before;
        if board.profile(&self.profile).is_some() || board.profiles.is_empty() {
            return bus_changed;
        }
        let kinematics = Kinematics::ALL.into_iter().find(|k| k.feature().is_some_and(|f| self.extra_features.iter().any(|e| e == f)));
        // The features switched off referred to the old profile
        self.removed_features.clear();
        match self.purpose {
            Some(purpose) => {
                self.set_purpose(catalog, purpose);
                if let Some(k) = kinematics.filter(|k| purpose.kinematics().contains(k)) {
                    self.set_kinematics(catalog, k);
                }
            }
            None => self.profile = board.profiles[0].id.clone(),
        }
        true
    }

    /// The purpose: the chosen one, else the one the features look like
    pub fn effective_purpose(&self, catalog: &Catalog) -> Option<Purpose> {
        self.purpose.or_else(|| self.resolve(catalog).ok().and_then(|r| Purpose::infer(&r.features)))
    }
}

impl ResolvedSpec<'_> {
    /// The kinematics this build compiles
    pub fn kinematics(&self) -> Kinematics {
        Kinematics::of(&self.features)
    }

    /// The numeric precision this build compiles
    pub fn precision(&self) -> Option<Precision> {
        Precision::of(&self.features)
    }

    /// Whether a feature comes with the purpose or the kinematics (shown locked: change the purpose
    /// or the kinematics instead)
    pub fn is_purpose_feature(&self, feature: &str) -> bool {
        let purpose = self.spec.purpose.or_else(|| Purpose::infer(&self.features));
        if self.fine_grained() {
            purpose.is_some_and(|p| p.required().contains(&feature)) || self.kinematics().feature() == Some(feature)
        } else {
            self.spec.purpose.is_some_and(|p| p.features().contains(&feature)) || Kinematics::all_features().any(|k| k == feature)
        }
    }
}

/// The parameters the schematic draws, by role (the inputs it links to)
pub mod targets {
    pub const WORLD_SIZE: &str = "DEFAULT_WORLD_SIZE_FU";
    pub const WORLD_CENTER: &str = "DEFAULT_WORLD_CENTER_FU";
    pub const HOMING_POINT: &str = "DEFAULT_WORLD_ORIGIN_WU";
    pub const PROBE_OFFSET: &str = "DEFAULT_PROBE_OFFSET_FU";
    pub const LASER_SPINDLE_OFFSET: &str = "DEFAULT_LASER_SPINDLE_OFFSET_FU";
    pub const HOME_OFFSET: &str = "DEFAULT_HOME_OFFSET_FU";
    pub const X_HOME_TO_MAX: &str = "X_HOME_TO_MAX";
    pub const Y_HOME_TO_MAX: &str = "Y_HOME_TO_MAX";
    pub const HOMING_FEED_RATE: &str = "HOMING_FEED_RATE_PS";
    pub const MAX_SPEED: &str = "DEFAULT_MAX_SPEED_PS";
    pub const INVERT_DIR: [(&str, &str); 4] =
        [("x", "INVERT_X_DIR"), ("y", "INVERT_Y_DIR"), ("z", "INVERT_Z_DIR"), ("e", "INVERT_E_DIR")];
}

/// The geometry of a build, in world units (mm), for the schematic. X, Y, Z only
#[derive(Clone, Debug, PartialEq)]
pub struct MachineGeometry {
    pub purpose: Option<Purpose>,
    pub kinematics: Kinematics,
    /// Which of X, Y, Z the build has
    pub axes: [bool; 3],
    /// Whether it has an extruder (E)
    pub has_e: bool,
    /// The world size (the travel of each axis)
    pub size: [f64; 3],
    /// Whether the size comes from the configuration (else a placeholder)
    pub size_known: [bool; 3],
    /// The world center
    pub center: [f64; 3],
    /// The offset to origin (the homing point), in world units: from the world origin
    pub min: [f64; 3],
    /// The home offset: where the logical origin (X0 Y0 Z0, the origin of the Frame Units values)
    /// is, from the world origin (`(0, 0, 0)` in world units)
    pub home_offset: [f64; 3],
    /// The geometry parameters and the margin after the area (soft bounds)
    pub layout: crate::geometry::GeometryLayout,
    /// Whether the end-stop of each axis is at the maximum of its travel (Z: never)
    pub endstop_max: [bool; 3],
    /// Whether the motor direction of each axis is inverted
    pub inverted: [bool; 3],
    /// The tool to probe offset (the probe position relative to the nozzle tip), when the build has a probe
    pub probe_offset: Option<[f64; 3]>,
    /// Where the probe touches the bed to home Z (X, Y), when the build has the parameter
    pub z_probe_point: Option<[f64; 2]>,
    /// The laser/spindle tool offset (its tip relative to the probe, or to the nozzle tip without a
    /// probe), on an FDM machine with
    /// a laser or a spindle (the build has the parameter)
    pub laser_spindle_offset: Option<[f64; 3]>,
    /// The parameters set by the configuration (overridden), for highlighting
    pub overridden: Vec<String>,
    /// The parameters compiled in this build (the schematic links only to those)
    pub params: Vec<String>,
}

impl MachineGeometry {
    /// The maximum corner of the world size box, drawn from the world origin (world coordinates)
    pub fn max(&self) -> [f64; 3] {
        self.size
    }

    /// Whether a parameter is compiled in this build
    pub fn has_param(&self, name: &str) -> bool {
        self.params.iter().any(|p| p == name)
    }

    /// Where the end-stop of an axis is, in world coordinates (its coordinate on that axis), as the
    /// firmware takes it (`get_native_endstop_position`): the offset to origin, the start of the
    /// travel, or for an axis homed towards its maximum the end of the travel, the offset to origin
    /// plus the world size
    pub fn endstop(&self, axis: usize) -> f64 {
        if self.endstop_max[axis] { self.min[axis] + self.size[axis] } else { self.min[axis] }
    }

    pub fn from_resolved(r: &ResolvedSpec) -> MachineGeometry {
        const XYZ: [&str; 3] = ["x", "y", "z"];
        let axes_present = r.axes();
        let axes = XYZ.map(|a| axes_present.contains(&a));
        let size_v = r.vector(targets::WORLD_SIZE);
        let center_v = r.vector(targets::WORLD_CENTER);
        let min_v = r.vector(targets::HOMING_POINT);
        let offset_v = r.vector(targets::HOME_OFFSET);
        let home_offset = XYZ.map(|a| offset_v.get(a).copied().unwrap_or(0.0));
        let mut size = [0.0; 3];
        let mut size_known = [false; 3];
        for (i, axis) in XYZ.iter().enumerate() {
            match size_v.get(*axis) {
                Some(v) if *v > 0.0 => {
                    size[i] = *v;
                    size_known[i] = true;
                }
                // A missing axis still gets a thin volume, so the drawing keeps its shape
                _ => size[i] = if axes[i] { 200.0 } else { 0.0 },
            }
        }
        let mut min = [0.0; 3];
        let mut center = [0.0; 3];
        for (i, axis) in XYZ.iter().enumerate() {
            min[i] = min_v.get(*axis).copied().unwrap_or(0.0);
            center[i] = center_v.get(*axis).copied().unwrap_or(size[i] / 2.0 - home_offset[i]);
        }
        let flag = |name: &str| r.catalog.param(name).is_some_and(|p| {
            !p.active_definitions(r.board, &r.features).is_empty()
                && matches!(r.effective_value(p), Some(crate::catalog::ParamValue::Scalar(v)) if v.trim() == "true")
        });
        let endstop_max = [
            axes[0] && flag(targets::X_HOME_TO_MAX) && r.kinematics() != Kinematics::Anthropomorphic,
            axes[1] && flag(targets::Y_HOME_TO_MAX) && r.kinematics() != Kinematics::Anthropomorphic,
            false,
        ];
        let inverted = [flag("INVERT_X_DIR"), flag("INVERT_Y_DIR"), flag("INVERT_Z_DIR")];
        let probe_offset = r.has_feature("with-probe").then(|| {
            let p = r.vector(targets::PROBE_OFFSET);
            XYZ.map(|a| p.get(a).copied().unwrap_or(0.0))
        });
        MachineGeometry {
            purpose: r.spec.effective_purpose(r.catalog),
            kinematics: r.kinematics(),
            axes,
            has_e: axes_present.contains(&"e"),
            size,
            size_known,
            center,
            min,
            home_offset,
            layout: r.geometry_layout(),
            endstop_max,
            inverted,
            probe_offset,
            z_probe_point: r
                .params()
                .iter()
                .any(|p| p.name == crate::geometry::Z_PROBE_POINT)
                .then(|| r.z_probe_point()),
            laser_spindle_offset: r.params().iter().any(|p| p.name == targets::LASER_SPINDLE_OFFSET).then(|| {
                let o = r.vector(targets::LASER_SPINDLE_OFFSET);
                XYZ.map(|a| o.get(a).copied().unwrap_or(0.0))
            }),
            overridden: r.spec.overrides.keys().cloned().collect(),
            params: r.params().iter().map(|p| p.name.clone()).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::catalog::ParamValue;

    /// The SKR Mini E3 has no debug probe attached in use: its default builds (the board alone, and
    /// each purpose with its defaults) must not compile defmt in (flash, and RTT for nobody)
    #[test]
    fn skr_mini_e3_defaults_build_without_defmt() {
        let catalog = real_catalog();
        let board = catalog.board("skr_mini_e3_v3").expect("the SKR Mini E3 V3 in the catalog");
        let mut specs = vec![BuildSpec::new(&board.id, &board.profiles[0].id)];
        for purpose in Purpose::ALL {
            let mut spec = BuildSpec::new(&board.id, &board.profiles[0].id);
            spec.set_purpose(&catalog, purpose);
            specs.push(spec);
        }
        for spec in specs {
            let resolved = spec.resolve(&catalog).expect("resolves");
            assert!(!resolved.features.has(FIRMWARE_CRATE, "with-defmt"), "{:?}: with-defmt", spec.purpose);
            assert!(
                !resolved.cargo_args().iter().any(|a| a.contains("defmt")),
                "{:?}: {:?}",
                spec.purpose,
                resolved.cargo_args()
            );
            assert!(!resolved.env().unwrap_or_default().contains_key("DEFMT_LOG"), "{:?}: DEFMT_LOG", spec.purpose);
        }
    }

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    #[test]
    fn ids_round_trip() {
        for p in Purpose::ALL {
            assert_eq!(Purpose::from_id(p.id()), Some(p));
        }
    }

    #[test]
    fn skr_mini_profiles_follow_the_purpose() {
        let catalog = real_catalog();
        let board = catalog.board("skr_mini_e3_v3").unwrap();
        assert_eq!(profile_for(&catalog, board, Purpose::Fdm).id, "skr_mini_e3_v3");
        assert!(purpose_support(&catalog, board, Purpose::Fdm).is_supported(), "{:?}", purpose_support(&catalog, board, Purpose::Fdm));
        // A laser on the SKR: the board feature plus the tool output, as supported as FDM (no purpose
        // profile to be "experimental" against)
        assert_eq!(purpose_support(&catalog, board, Purpose::Laser), Support::Profile);
        assert!(purpose_extra_features(&catalog, board, Purpose::Laser).contains(&"with-laser-or-spindle".to_string()));
        // The SKR board crate has no anthropomorphic kinematics (printhor does not forward it)
        assert!(!purpose_support(&catalog, board, Purpose::Robot).is_supported());
    }

    #[test]
    fn the_nucleo_l476rg_can_be_a_robot_without_the_arcs() {
        let catalog = real_catalog();
        // The L476RG (the F410RB board code does not implement the anthropomorphic kinematics)
        let board = catalog.board("nucleo64_l476rg").unwrap();
        assert!(purpose_support(&catalog, board, Purpose::Robot).is_supported());
        assert!(purpose_support(&catalog, board, Purpose::RobotArm).is_supported());
        let mut spec = BuildSpec::new("nucleo64_l476rg", &board.profiles[0].id);
        spec.with_arcs_then_robot(&catalog);
    }

    impl BuildSpec {
        /// Robot purpose with the arcs on: they clash with its I and J axes. The purpose switches
        /// them off; switched on again, the build would fail (a validation error)
        fn with_arcs_then_robot(&mut self, catalog: &Catalog) {
            self.set_feature(catalog, "with-arcs", true);
            self.set_purpose(catalog, Purpose::Robot);
            let r = self.resolve(catalog).unwrap();
            assert!(!r.has_feature("with-arcs") && r.has_feature("with-i-axis") && r.has_feature("with-motion-broadcast"));
            assert_eq!(r.kinematics(), Kinematics::Anthropomorphic);
            let issues = crate::validate::validate(catalog, self);
            assert!(!issues.iter().any(|i| i.code == "conflict"), "{issues:?}");
            self.set_feature(catalog, "with-arcs", true);
            let issues = crate::validate::validate(catalog, self);
            assert!(issues.iter().any(|i| i.code == "conflict" && i.message.contains("with-arcs")), "{issues:?}");
        }
    }

    #[test]
    fn single_profile_boards_get_the_purpose_features() {
        // The robot does not build on the Raspberry Pi Pico (anthropomorphic kinematics)
        let catalog = real_catalog();
        let mut pico = BuildSpec::new("rpi_pico", "rp-2040");
        pico.set_purpose(&catalog, Purpose::Robot);
        assert!(!kinematics_support(&catalog, &pico, Kinematics::Anthropomorphic).is_supported());
        let board = catalog.board("nucleo64_l476rg").unwrap();
        assert!(purpose_support(&catalog, board, Purpose::Robot).is_supported());
        let mut spec = BuildSpec::new("nucleo64_l476rg", "nucleo64-l476rg");
        spec.set_purpose(&catalog, Purpose::Robot);
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.kinematics(), Kinematics::Anthropomorphic);
        assert!(r.has_feature("with-motion-broadcast") && r.has_feature("with-i2c") && r.has_feature("with-w-axis"));
        // The kinematics is explicit
        assert!(spec.extra_features.contains(&"with-motion-anthropomorphic-kinematics".to_string()));
        let issues = crate::validate::validate(&catalog, &spec);
        assert!(!crate::validate::has_errors(&issues), "{issues:?}");
    }

    #[test]
    fn changing_the_purpose_replaces_its_features_and_keeps_the_rest() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.extra_features.push("with-input-shaping".into());
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), ParamValue::Scalar("30000".into()));
        spec.set_purpose(&catalog, Purpose::Cnc);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("with-laser-or-spindle") && r.has_feature("with-coolant") && !r.has_feature("with-hot-end"));
        spec.set_kinematics(&catalog, Kinematics::CoreXy);
        assert_eq!(spec.resolve(&catalog).unwrap().kinematics(), Kinematics::CoreXy);

        spec.set_purpose(&catalog, Purpose::Fdm);
        assert_eq!(spec.profile, "skr_mini_e3_v3");
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.has_feature("with-laser-or-spindle") && !r.has_feature("with-coolant") && r.has_feature("with-hot-end"));
        assert!(spec.extra_features.contains(&"with-input-shaping".to_string()));
        assert_eq!(spec.overrides.len(), 1);
        // Core-XY suits a printer too: kept
        assert_eq!(spec.resolve(&catalog).unwrap().kinematics(), Kinematics::CoreXy);
        assert_eq!(spec.effective_purpose(&catalog), Some(Purpose::Fdm));
    }

    #[test]
    fn kinematics_support_on_a_board() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, Purpose::Fdm);
        assert_eq!(kinematics_support(&catalog, &spec, Kinematics::Cartesian), Support::Profile);
        assert_eq!(
            kinematics_support(&catalog, &spec, Kinematics::CoreXy),
            Support::Features(vec!["with-motion-core-xy-kinematics".into()])
        );
        assert!(!kinematics_support(&catalog, &spec, Kinematics::Anthropomorphic).is_supported());
    }

    #[test]
    fn the_precision_of_a_profile_can_be_raised_not_lowered() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        // Fine-grained features: the precision of the profile is one more feature, no floor
        assert_eq!(precision_floor(&catalog, &spec), None);
        assert_eq!(spec.resolve(&catalog).unwrap().precision(), Some(Precision::F32));
        spec.set_precision(&catalog, Precision::Fixed128);
        assert_eq!(spec.extra_features, ["fixed-point-128-impl"]);
        assert_eq!(spec.removed_features, ["float-point-f32-impl"]);
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("fixed-point-128-impl") && !r.has_feature("float-point-f32-impl"));
        spec.set_precision(&catalog, Precision::F64);
        assert_eq!(spec.extra_features, ["float-point-f64-impl"]);
        // Back to the profile's f32: nothing added or removed
        spec.set_precision(&catalog, Precision::F32);
        assert!(spec.extra_features.is_empty() && spec.removed_features.is_empty());
        // Several precisions are not a conflict: no validation error
        spec.extra_features = vec!["float-point-f64-impl".into()];
        assert!(!crate::validate::has_errors(&crate::validate::validate(&catalog, &spec)));
    }

    /// Qfplib-M0's precision: on a Cortex-M0+ with a licence note, an error on another core
    #[test]
    fn the_qfplib_precision_only_on_a_cortex_m0() {
        let catalog = real_catalog();
        let issues = |spec: &BuildSpec| crate::validate::validate(&catalog, spec);
        let mut spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        spec.set_precision(&catalog, Precision::F32Qfplib);
        assert_eq!(spec.resolve(&catalog).unwrap().precision(), Some(Precision::F32Qfplib));
        assert!(!crate::validate::has_errors(&issues(&spec)));
        assert!(issues(&spec).iter().any(|i| i.code == "precision-licence"));
        let board = |id: &str| catalog.board(id).unwrap();
        assert!(Precision::F32Qfplib.runs_on(board("skr_mini_e3_v3")));
        assert!(!Precision::F32Qfplib.runs_on(board("mks_robin_nano_v3_1")));
        assert!(Precision::ALL.iter().all(|p| *p == Precision::F32Qfplib || p.runs_on(board("mks_robin_nano_v3_1"))));
        let mut spec = BuildSpec::new("mks_robin_nano_v3_1", "mks_robin_nano_fdm");
        spec.extra_features = vec!["float-point-f32-qfplib-impl".into()];
        assert!(issues(&spec).iter().any(|i| i.code == "precision-core"));
    }

    #[test]
    fn purpose_inferred_from_old_configurations() {
        let catalog = real_catalog();
        let spec = BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        assert_eq!(spec.effective_purpose(&catalog), Some(Purpose::Fdm));
        let spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        assert_eq!(spec.effective_purpose(&catalog), None);
    }

    #[test]
    fn geometry_of_the_skr_follows_the_overrides() {
        let catalog = real_catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, Purpose::Fdm);
        spec.set_feature(&catalog, "with-probe", true);
        let g = MachineGeometry::from_resolved(&spec.resolve(&catalog).unwrap());
        assert_eq!(g.axes, [true, true, true]);
        assert!(g.has_e);
        assert!(g.size_known.iter().all(|k| *k));
        assert!(g.probe_offset.is_some());
        assert_eq!(g.endstop_max, [false, false, false]);

        spec.overrides.insert("X_HOME_TO_MAX".into(), ParamValue::Scalar("true".into()));
        spec.overrides.insert(
            "DEFAULT_WORLD_SIZE_FU".into(),
            ParamValue::Vector([("x".to_string(), "300".to_string())].into_iter().collect()),
        );
        let g = MachineGeometry::from_resolved(&spec.resolve(&catalog).unwrap());
        assert_eq!(g.size[0], 300.0);
        assert_eq!(g.endstop_max, [true, false, false]);
        // The end of the travel, as the firmware: the offset to origin plus the world size
        assert_eq!(g.endstop(0), g.min[0] + 300.0);
        assert_eq!(g.endstop(1), g.min[1]);
    }
}

/// Features always kept for the advanced view: low-level switches of the thermal readings and the
/// logging backends
pub const ADVANCED_FEATURES: [&str; 4] = ["bypass-hotend", "bypass-hotbed", "with-defmt", "with-log"];

/// The axes a purpose usually needs: FDM X, Y, Z, E; CNC and laser X, Y, Z; a robot all of them
/// (its joints). `None`: every axis
pub fn usual_axes(purpose: Purpose) -> Option<&'static [&'static str]> {
    match purpose {
        Purpose::Fdm => Some(&["x", "y", "z", "e"]),
        Purpose::Cnc | Purpose::Laser => Some(&["x", "y", "z"]),
        Purpose::Robot | Purpose::RobotArm => None,
    }
}

/// Whether a feature is never offered on this board, not even in the advanced view (an enabled
/// one is shown anyway: the caller keeps it): the native backend's own features, the motion on its
/// own core and the step interrupt in RAM on a single-core board (the SKR Mini E3's `motion-in-ram`
/// brings the latter in: shown then, read-only), and the motion in RAM on a board without the
/// linker script that places it (the SKR Mini E3 only)
pub fn feature_is_hidden(board: &crate::catalog::Board, feature: &str) -> bool {
    crate::catalog::is_native_only(feature)
        || (matches!(feature, "with-motion-core" | "step-isr-in-ram") && !board.is_multicore())
        || (feature == "motion-in-ram" && board.crate_name != "printhor-hwi_skr_mini_e3")
        // The bus of the SD card of another board (SDIO: the boards with an SD card on it only)
        || (matches!(feature, "sd-card-uses-spi" | "sd-card-uses-sdio") && feature != board.sd_card_bus.bus_feature())
        || (feature == "with-sdio" && feature != board.sd_card_bus.bus())
}

/// Whether a feature is only offered in the advanced view for this board and purpose (an enabled
/// feature is shown anyway: the caller keeps it):
///
/// - the switches of [ADVANCED_FEATURES];
/// - `with-coolant` unless the machine is a CNC;
/// - the axes the purpose does not usually need ([usual_axes]);
/// - `with-motion-core` and `step-isr-in-ram` (and on a multicore board only: [feature_is_hidden]);
/// - `with-motion-broadcast` unless the machine is a robot (anthropomorphic legs);
pub fn feature_is_advanced(_board: &crate::catalog::Board, purpose: Option<Purpose>, feature: &str) -> bool {
    if ADVANCED_FEATURES.contains(&feature) {
        return true;
    }
    match feature {
        "with-coolant" => purpose.is_some_and(|p| p != Purpose::Cnc),
        // Only offered in the advanced view (and only on a multicore board: [feature_is_hidden])
        "with-motion-core" | "step-isr-in-ram" => true,
        "with-motion-broadcast" => purpose.is_some_and(|p| p != Purpose::Robot),
        _ => match (feature.strip_prefix("with-").and_then(|f| f.strip_suffix("-axis")), purpose.and_then(usual_axes)) {
            (Some(axis), Some(usual)) => !usual.contains(&axis),
            _ => false,
        },
    }
}

#[cfg(test)]
mod visibility_tests {
    use super::*;

    /// The catalog of this checkout (the boards are real ones)
    fn catalog() -> crate::Catalog {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../catalog/catalog.json");
        crate::Catalog::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
    }

    /// A configuration saved with `adc-is-async` (an FDM default until printhor dropped it) builds
    /// the same firmware without it: no error, not in the command line, the same fingerprint
    #[test]
    fn a_retired_feature_is_left_out() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", &catalog.board("skr_mini_e3_v3").unwrap().profiles[0].id);
        spec.set_purpose(&catalog, Purpose::Fdm);
        let clean = spec.clone();
        spec.extra_features.push("adc-is-async".into());
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.has_feature("adc-is-async"));
        assert!(!r.command_line().unwrap().contains("adc-is-async"));
        let issues = crate::validate::validate(&catalog, &spec);
        assert!(!issues.iter().any(|i| i.code == "unknown-feature"), "{issues:?}");
        assert_eq!(spec.fingerprint(), clean.fingerprint());
        assert!(spec.drop_retired_features() && !spec.drop_retired_features());
        assert_eq!(spec, clean);
    }

    /// The defaults of each purpose, on every board where they build: the pressure advance and the
    /// input shaping on the FDM; the arcs on every machine but the robots;
    /// the Trinamic drivers wherever steppers move; the EEPROM on the FDM, the CNC and the laser
    #[test]
    fn purpose_defaults_on_every_board_that_builds_them() {
        let catalog = catalog();
        let expected = |purpose: Purpose, feature: &str| match feature {
            "with-pressure-advance" | "with-input-shaping" => purpose == Purpose::Fdm,
            "with-arcs" | "with-eeprom" => matches!(purpose, Purpose::Fdm | Purpose::Cnc | Purpose::Laser),
            "with-trinamic" => purpose != Purpose::Robot,
            _ => unreachable!(),
        };
        for board in catalog.boards.iter().filter(|b| !b.board_features.is_empty()) {
            for purpose in Purpose::ALL.into_iter().filter(|p| purpose_support(&catalog, board, *p).is_supported()) {
                let mut spec = BuildSpec::new(&board.id, &board.profiles[0].id);
                spec.set_purpose(&catalog, purpose);
                let r = spec.resolve(&catalog).unwrap();
                for feature in ["with-arcs", "with-pressure-advance", "with-input-shaping", "with-trinamic", "with-eeprom"] {
                    let builds = board_implements(&catalog, board, feature) && !board.broken_features.contains_key(feature);
                    assert_eq!(
                        r.has_feature(feature),
                        builds && expected(purpose, feature),
                        "{feature} on {} for {purpose:?}",
                        board.id
                    );
                }
            }
        }
    }

    #[test]
    fn advanced_features_by_board_and_purpose() {
        let catalog = catalog();
        let skr = catalog.board("skr_mini_e3_v3").unwrap();
        let pico = catalog.board("skr_pico_v1").unwrap();
        assert!(!skr.is_multicore() && pico.is_multicore() && pico.is_raspberry_pi() && !skr.is_raspberry_pi());
        assert!(!skr.is_high_performance() && !pico.is_high_performance());
        let adv = |b, p, f| feature_is_advanced(b, Some(p), f);
        assert!(adv(skr, Purpose::Fdm, "with-coolant") && !adv(skr, Purpose::Cnc, "with-coolant"));
        assert!(!adv(skr, Purpose::Fdm, "with-e-axis") && adv(skr, Purpose::Fdm, "with-a-axis"));
        assert!(adv(skr, Purpose::Cnc, "with-e-axis") && adv(skr, Purpose::Laser, "with-e-axis") && !adv(skr, Purpose::Cnc, "with-z-axis"));
        assert!(!adv(pico, Purpose::Robot, "with-k-axis"));
        assert!(adv(skr, Purpose::Fdm, "with-motion-core") && adv(pico, Purpose::Fdm, "with-motion-core"));
        assert!(feature_is_hidden(skr, "with-motion-core") && feature_is_hidden(skr, "step-isr-in-ram"));
        assert!(!feature_is_hidden(pico, "with-motion-core") && !feature_is_hidden(pico, "step-isr-in-ram"));
        assert!(!feature_is_hidden(skr, "motion-in-ram") && feature_is_hidden(pico, "motion-in-ram"));
        assert!(board_implements(&catalog, skr, "motion-in-ram") && !board_implements(&catalog, pico, "motion-in-ram"));
        assert!(feature_is_hidden(pico, "with-log") && feature_is_hidden(skr, "integration-test"));
        assert!(adv(skr, Purpose::Fdm, "with-motion-broadcast") && !adv(skr, Purpose::Robot, "with-motion-broadcast"));
        assert!(adv(skr, Purpose::Fdm, "step-isr-in-ram") && adv(pico, Purpose::Fdm, "step-isr-in-ram"));
        assert!(adv(pico, Purpose::Cnc, "with-defmt") && adv(skr, Purpose::Fdm, "bypass-hotbed"));
        assert!(!adv(skr, Purpose::Fdm, "with-arcs") && !feature_is_advanced(skr, None, "with-a-axis"));
    }

    #[test]
    fn flash_bank_of_the_stm32g0b1() {
        let catalog = catalog();
        let skr = catalog.board("skr_mini_e3_v3").unwrap();
        use crate::validate::{Severity, flash_bank_issue};
        // 512 KB in two banks of 256 KB, the firmware at 8 KB
        assert!(flash_bank_issue(skr, 248 * 1024, Some(240 * 1024)).is_none());
        assert!(flash_bank_issue(skr, 248 * 1024, None).is_none());
        // Only the code counts: an image past the bank with its code before it is fine
        assert!(flash_bank_issue(skr, 260 * 1024, Some(248 * 1024)).is_none());
        let issue = flash_bank_issue(skr, 260 * 1024, Some(250 * 1024)).unwrap();
        assert_eq!(issue.severity, Severity::Warning);
        assert!(issue.message.contains("2.2.10") && issue.url.as_deref().is_some_and(|u| u.contains("es0548")));
        assert!(issue.message.contains("code of the firmware ends 2 KB past"), "{}", issue.message);
        // Where the code ends unknown: a note
        let issue = flash_bank_issue(skr, 250 * 1024, None).unwrap();
        assert_eq!(issue.severity, Severity::Info);
        assert!(issue.message.contains("image ends 2 KB past"), "{}", issue.message);
        let pico = catalog.board("skr_pico_v1").unwrap();
        assert!(flash_bank_issue(pico, 1 << 20, Some(1 << 20)).is_none());
    }

    /// The build is the board alone plus explicit fine-grained features: no profile features
    #[test]
    fn fine_grained_builds() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, Purpose::Fdm);
        let r = spec.resolve(&catalog).unwrap();
        assert_eq!(r.requested[0], "skr_mini_e3_v3");
        assert!(!r.requested.iter().any(|f| f.ends_with("_fdm") || f.ends_with("_base") || f.starts_with("cartessian-")), "{:?}", r.requested);
        // Cartesian is printhor's default, but explicit
        assert!(r.requested.contains(&"with-motion-cartessian-kinematics".to_string()));
        assert!(r.cargo_args().join(" ").contains("--features skr_mini_e3_v3,"));
        // A configuration saved without a kinematics feature: Cartesian, explicit
        let bare = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        assert!(bare.resolve(&catalog).unwrap().requested.contains(&"with-motion-cartessian-kinematics".to_string()));
        // An FDM printer: these can be switched on and off, the extruder and the hot-end cannot
        for f in [
            "with-fan-layer", "with-hot-bed", "with-motion-chaining", "with-arcs", "with-beziers", "with-ps-on", "with-probe",
            "with-trinamic", "with-sd-card", "with-print-job", "with-eeprom", "marlin-compat",
        ] {
            assert!(!r.is_purpose_feature(f), "{f}");
            let mut on = spec.clone();
            on.set_feature(&catalog, f, true);
            assert!(on.resolve(&catalog).unwrap().has_feature(f), "{f} on");
            let mut off = on.clone();
            // The print jobs (on by default) keep the SD card they need
            if f == "with-sd-card" {
                off.set_feature(&catalog, "with-print-job", false);
            }
            off.set_feature(&catalog, f, false);
            assert!(!off.resolve(&catalog).unwrap().has_feature(f), "{f} off");
        }
        assert!(r.is_purpose_feature("with-hot-end") && r.is_purpose_feature("with-e-axis"));
        assert!(r.is_purpose_feature("with-motion-cartessian-kinematics"));
    }

    /// The print jobs bring the SD card; the SD card brings SPI and the SD over SPI, read-only.
    /// The SD over SPI is automatic: never by hand, off without an SD card
    #[test]
    fn the_sd_card_requires_spi() {
        let catalog = catalog();
        for (board, profile) in [("skr_mini_e3_v3", "skr_mini_e3_v3"), ("skr_pico_v1", "skr_pico_v1"), ("mks_robin_nano_v3_1", "mks_robin_nano")] {
            let mut spec = BuildSpec::new(board, profile);
            spec.set_purpose(&catalog, Purpose::Fdm);
            for f in ["with-sd-card", "with-print-job", "with-spi"] {
                spec.set_feature(&catalog, f, false);
            }
            let r = spec.resolve(&catalog).unwrap();
            assert!(!r.has_feature("sd-card-uses-spi") && !r.has_feature("with-sd-card"), "{board}: off without an SD card");
            // By hand: no effect
            let mut by_hand = spec.clone();
            by_hand.set_feature(&catalog, "sd-card-uses-spi", true);
            assert!(!by_hand.resolve(&catalog).unwrap().has_feature("sd-card-uses-spi"), "{board}");
            // The print jobs: the SD card, SPI and the SD over SPI, none of them chosen
            let mut jobs = spec.clone();
            jobs.set_feature(&catalog, "with-print-job", true);
            let r = jobs.resolve(&catalog).unwrap();
            for required in ["with-sd-card", "with-spi", "sd-card-uses-spi"] {
                assert!(r.has_feature(required) && !r.is_chosen(required), "{board} print jobs: {required}");
            }
            assert!(r.is_automatic("sd-card-uses-spi"));
            // Switching the SD card or SPI off does not take them away while needed
            jobs.set_feature(&catalog, "with-sd-card", false);
            jobs.set_feature(&catalog, "with-spi", false);
            let r = jobs.resolve(&catalog).unwrap();
            assert!(r.has_feature("with-sd-card") && r.has_feature("with-spi") && r.has_feature("sd-card-uses-spi"), "{board}");
            // The SD card alone: SPI and the SD over SPI
            let mut sd = spec.clone();
            sd.set_feature(&catalog, "with-sd-card", true);
            let r = sd.resolve(&catalog).unwrap();
            assert!(r.has_feature("with-spi") && r.has_feature("sd-card-uses-spi") && !r.has_feature("with-print-job"), "{board}");
        }
    }

    /// The MKS Robin Nano V1.2: the settings in its AT24C16 (`with-eeprom`, a default) and its USB
    /// port (the CH340 on USART3) as the serial port 1 (the default) or as the serial USB, not both
    #[test]
    fn the_robin_nano_v1_2_builds_the_eeprom_and_the_serial_usb() {
        let catalog = catalog();
        let errors = |spec: &BuildSpec| -> Vec<String> {
            crate::validate::validate(&catalog, spec)
                .into_iter()
                .filter(|i| i.severity == crate::validate::Severity::Error)
                .map(|i| i.code.to_string())
                .collect()
        };
        for profile in ["mks_robin_nano_v1_2", "mks_robin_nano_v1_2_fdm"] {
            let mut spec = BuildSpec::new("mks_robin_nano_v1_2", profile);
            let r = spec.resolve(&catalog).unwrap();
            assert!(r.has_feature("with-eeprom") && r.is_profile_default("with-eeprom"), "{profile}");
            assert!(r.has_feature("with-serial-port-1") && !r.has_feature("with-serial-usb"), "{profile}");
            assert!(errors(&spec).is_empty(), "{profile}: {:?}", errors(&spec));
            // The serial USB with the serial port 1: the same port
            spec.set_feature(&catalog, "with-serial-usb", true);
            assert!(errors(&spec).contains(&"board-conflict".to_string()), "{profile}");
            // In its place: it builds
            spec.set_feature(&catalog, "with-serial-port-1", false);
            let r = spec.resolve(&catalog).unwrap();
            assert!(r.has_feature("with-serial-usb") && !r.has_feature("with-serial-port-1"), "{profile}");
            assert!(errors(&spec).is_empty(), "{profile}: {:?}", errors(&spec));
            assert!(r.cargo_args().join(" ").contains("with-serial-usb"), "{profile}");
        }
    }

    /// `with-ps-on-default-on`: a default of every board, which can be turned off
    #[test]
    fn the_power_supply_is_on_at_boot_by_default_on_every_board() {
        let catalog = catalog();
        const FEATURE: &str = "with-ps-on-default-on";
        for board in &catalog.boards {
            for profile in &board.profiles {
                let mut spec = BuildSpec::new(&board.id, &profile.id);
                let r = spec.resolve(&catalog).unwrap();
                assert!(r.has_feature(FEATURE), "{} {}: on by default", board.id, profile.id);
                assert!(r.is_profile_default(FEATURE), "{} {}: a default, not required", board.id, profile.id);
                // It can be turned off: then not in the build
                spec.set_feature(&catalog, FEATURE, false);
                let r = spec.resolve(&catalog).unwrap();
                assert!(!r.has_feature(FEATURE), "{} {}: off", board.id, profile.id);
                assert!(!r.cargo_args().join(" ").contains(FEATURE), "{} {}", board.id, profile.id);
            }
        }
    }

    /// The defaults of every purpose, on the boards that implement them
    #[test]
    fn purpose_defaults_follow_the_board() {
        let catalog = catalog();
        let on = |board: &str, profile: &str, purpose: Purpose| {
            let mut spec = BuildSpec::new(board, profile);
            spec.set_purpose(&catalog, purpose);
            let r = spec.resolve(&catalog).unwrap();
            println!("{board} {purpose:?}: {}", r.cargo_args().join(" "));
            let features: Vec<String> = r.features.of(FIRMWARE_CRATE).iter().cloned().collect();
            move |f: &str| features.iter().any(|x| x == f)
        };
        let skr = on("skr_mini_e3_v3", "skr_mini_e3_v3", Purpose::Fdm);
        for f in ["with-motion-chaining", "with-ps-on", "with-probe", "with-homing", "with-endstops", "marlin-compat", "with-print-job", "with-sd-card", "sd-card-uses-spi", "with-serial-port-2"] {
            assert!(skr(f), "SKR Mini FDM: {f}");
        }
        let laser = on("skr_mini_e3_v3", "skr_mini_e3_v3", Purpose::Laser);
        assert!(laser("with-print-job") && !laser("marlin-compat"));
        let robot = on("nucleo64_l476rg", "nucleo64-l476rg", Purpose::Robot);
        assert!(robot("with-probe") && !robot("with-print-job"));
        // The F410RB has no SD card over SPI: its CNC goes without
        let f410 = on("nucleo64_f410rb", "nucleo64-f410rb", Purpose::Cnc);
        assert!(!f410("with-sd-card") && !f410("with-spi") && f410("with-motion-chaining"));
        // The robot only where its kinematics builds
        for board in ["skr_pico_v1", "mks_robin_nano_v3_1", "nucleo64_f410rb"] {
            let b = catalog.board(board).unwrap();
            assert!(!purpose_support(&catalog, b, Purpose::Robot).is_supported(), "{board}");
            assert!(!purpose_support(&catalog, b, Purpose::RobotArm).is_supported(), "{board}");
        }
        assert!(purpose_support(&catalog, catalog.board("nucleo64_l476rg").unwrap(), Purpose::Robot).is_supported());
        // The homing brings its end-stops
        assert!(skr("with-homing"));
        // Not where they share a pin with what the purpose requires: the SKR Pico's PS-ON and the
        // MKS's probe with the laser
        assert!(on("skr_pico_v1", "skr_pico_v1", Purpose::Fdm)("with-ps-on"));
        assert!(!on("skr_pico_v1", "skr_pico_v1", Purpose::Laser)("with-ps-on"));
        assert!(on("mks_robin_nano_v3_1", "mks_robin_nano", Purpose::Fdm)("with-probe"));
        assert!(!on("mks_robin_nano_v3_1", "mks_robin_nano", Purpose::Cnc)("with-probe"));
        // The SD card on its bus: SDIO on the MKS Robin Nano V1.2 (no SPI), SPI on the others
        let v12 = on("mks_robin_nano_v1_2", "mks_robin_nano_v1_2", Purpose::Fdm);
        assert!(v12("with-print-job") && v12("with-sd-card") && v12("sd-card-uses-sdio") && v12("with-sdio"));
        assert!(!v12("with-spi") && !v12("sd-card-uses-spi"), "SPI is off on the V1.2");
        assert!(!skr("with-sdio"));
        // The SDIO bus only where an SD card is on it
        assert!(feature_is_hidden(catalog.board("skr_mini_e3_v3").unwrap(), "with-sdio"));
        assert!(!feature_is_hidden(catalog.board("mks_robin_nano_v1_2").unwrap(), "with-sdio"));
        assert!(v12("with-hot-end") && v12("with-probe"));
        assert!(skr("sd-card-uses-spi") && !skr("sd-card-uses-sdio"));
        // Nor what does not fit: the chaining of an FDM printer on the F410RB
        let f410_fdm = on("nucleo64_f410rb", "nucleo64-f410rb", Purpose::Fdm);
        assert!(!f410_fdm("with-motion-chaining") && f410_fdm("with-hot-end") && f410_fdm("with-probe"));
        // Printed for the real builds of every board and purpose (`-- --nocapture`)
        for (board, profile) in [
            ("skr_mini_e3_v3", "skr_mini_e3_v3"),
            ("skr_pico_v1", "skr_pico_v1"),
            ("mks_robin_nano_v3_1", "mks_robin_nano"),
            ("mks_robin_nano_v1_2", "mks_robin_nano_v1_2"),
            ("nucleo64_l476rg", "nucleo64-l476rg"),
            ("nucleo64_f410rb", "nucleo64-f410rb"),
        ] {
            for purpose in Purpose::ALL {
                let b = catalog.board(board).unwrap();
                if purpose_support(&catalog, b, purpose).is_supported() {
                    let _ = on(board, profile, purpose);
                }
            }
        }
    }

    /// A feature the board crate declares but that does not build on the board
    #[test]
    fn broken_features_are_errors() {
        let catalog = catalog();
        let board = catalog.board("nucleo64_f410rb").unwrap();
        assert!(board.broken_features.contains_key("with-fan-layer"));
        let mut spec = BuildSpec::new("nucleo64_f410rb", "nucleo64-f410rb");
        spec.set_feature(&catalog, "with-fan-layer", true);
        let issues = crate::validate::validate(&catalog, &spec);
        assert!(issues.iter().any(|i| i.code == "broken-feature"), "{issues:?}");
        // An FDM printer needs no layer fan: it can be chosen, without it
        assert!(purpose_support(&catalog, board, Purpose::Fdm).is_supported(), "{:?}", purpose_support(&catalog, board, Purpose::Fdm));
        assert!(purpose_support(&catalog, board, Purpose::Cnc).is_supported());
    }

    /// A configuration saved when the MKS Robin Nano V1.2 had its SD card on SPI keeps `with-spi`:
    /// the board uses SDIO, the SPI features go
    #[test]
    fn a_saved_configuration_follows_the_sd_bus_of_the_board() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("mks_robin_nano_v1_2", "mks_robin_nano_v1_2");
        spec.set_purpose(&catalog, Purpose::Fdm);
        spec.extra_features.extend(["with-spi".to_string(), "sd-card-uses-spi".to_string()]);
        assert!(spec.adapt_to(&catalog), "it changed");
        let r = spec.resolve(&catalog).unwrap();
        assert!(!r.has_feature("with-spi") && r.has_feature("with-sdio") && r.has_feature("sd-card-uses-sdio"));
        assert!(!crate::validate::validate(&catalog, &spec).iter().any(|i| i.severity == crate::validate::Severity::Error), "it builds");
        assert!(!spec.adapt_to(&catalog), "nothing more to adapt");
    }

    /// A configuration saved with a profile that no longer exists (removed from Cargo.toml)
    /// follows the catalog: its purpose picks the profile again, the rest is kept
    #[test]
    fn configurations_adapt_to_removed_profiles() {
        let catalog = catalog();
        let mut spec = BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3_gone");
        spec.purpose = Some(Purpose::Fdm);
        spec.extra_features = vec!["with-input-shaping".into(), "with-motion-core-xy-kinematics".into()];
        spec.overrides.insert("STEP_PLANNER_CLOCK_FREQUENCY".into(), crate::catalog::ParamValue::Scalar("30000".into()));
        assert!(spec.resolve(&catalog).is_err());
        assert!(spec.adapt_to(&catalog));
        let r = spec.resolve(&catalog).unwrap();
        assert!(catalog.board("skr_mini_e3_v3").unwrap().profile(&spec.profile).is_some());
        assert!(r.has_feature("with-input-shaping") && r.has_feature("with-hot-end"));
        assert_eq!(r.kinematics(), Kinematics::CoreXy);
        assert_eq!(spec.overrides.len(), 1);
        // A known profile: nothing to do
        assert!(!spec.adapt_to(&catalog));
    }
}
