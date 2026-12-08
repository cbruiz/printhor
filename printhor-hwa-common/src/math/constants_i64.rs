
use crate::math::{Real, RealImpl};

// -----------------------------------------------------------------------------
// Basic constants
// -----------------------------------------------------------------------------

pub const ZERO: Real =
    Real::from_inner(RealImpl::from_bits(0));

pub const HALF: Real =
    Real::from_inner(RealImpl::from_bits(2_147_483_648));

pub const ONE_AND_HALF: Real =
    Real::from_inner(RealImpl::from_bits(6_442_450_944));

pub const ONE: Real =
    Real::from_inner(RealImpl::from_bits(4_294_967_296));

pub const TWO: Real =
    Real::from_inner(RealImpl::from_bits(8_589_934_592));

/// 3.0
pub const THREE: Real =
    Real::from_inner(RealImpl::from_bits(12_884_901_888));

/// 4.0
pub const FOUR: Real =
    Real::from_inner(RealImpl::from_bits(17_179_869_184));

/// 6.0
pub const SIX: Real =
    Real::from_inner(RealImpl::from_bits(25_769_803_776));

pub const EIGHT: Real =
    Real::from_inner(RealImpl::from_bits(34_359_738_368));

pub const NINE: Real =
    Real::from_inner(RealImpl::from_bits(38_654_705_664));

/// 1.0 / 6.0
pub const SIXTH: Real =
    Real::from_inner(RealImpl::from_bits(715_827_883));

pub const TWENTY_SEVEN: Real =
    Real::from_inner(RealImpl::from_bits(115_964_116_992));

// -----------------------------------------------------------------------------
// Precision constants
// -----------------------------------------------------------------------------

/// Equivalent to f32::EPSILON.
///
/// This preserves the original numerical value (2^-23),
/// not the minimum representable Q31.32 value.
pub const EPSILON: Real =
    Real::from_inner(RealImpl::from_bits(512));

// -----------------------------------------------------------------------------
// Large constants
// -----------------------------------------------------------------------------

#[allow(unused)]
pub const ONE_HUNDRED: Real =
    Real::from_inner(RealImpl::from_bits(429_496_729_600));

#[allow(unused)]
pub const ONE_THOUSAND: Real =
    Real::from_inner(RealImpl::from_bits(4_294_967_296_000));

#[allow(unused)]
pub const ONE_MILLION: Real =
    Real::from_inner(RealImpl::from_bits(4_294_967_296_000_000));

// -----------------------------------------------------------------------------
// Mathematical constants
// -----------------------------------------------------------------------------

/// Pi, rounded to the nearest Q31.32 representable value.
pub const PI: Real =
    Real::from_inner(RealImpl::from_bits(13_493_037_705));

// -----------------------------------------------------------------------------
// Motion-profile polynomial constants
// -----------------------------------------------------------------------------

/// 1.0 / 3.0
pub const THIRD: Real =
    Real::from_inner(RealImpl::from_bits(1_431_655_765));

/// 2.0 / 3.0
pub const TWO_THIRDS: Real =
    Real::from_inner(RealImpl::from_bits(2_863_311_531));

/// 1.0 / 10.0
pub const TENTH: Real =
    Real::from_inner(RealImpl::from_bits(429_496_730));

/// 5.0
pub const FIVE: Real =
    Real::from_inner(RealImpl::from_bits(21_474_836_480));

/// 10.0
pub const TEN: Real =
    Real::from_inner(RealImpl::from_bits(42_949_672_960));

/// 12.0
pub const TWELVE: Real =
    Real::from_inner(RealImpl::from_bits(51_539_607_552));

/// 15.0
pub const FIFTEEN: Real =
    Real::from_inner(RealImpl::from_bits(64_424_509_440));

/// 20.0
pub const TWENTY: Real =
    Real::from_inner(RealImpl::from_bits(85_899_345_920));

/// 30.0
pub const THIRTY: Real =
    Real::from_inner(RealImpl::from_bits(128_849_018_880));

/// 60.0
pub const SIXTY: Real =
    Real::from_inner(RealImpl::from_bits(257_698_037_760));

/// 7.0
pub const SEVEN: Real =
    Real::from_inner(RealImpl::from_bits(30_064_771_072));

/// 1.0 / 4.0
pub const QUARTER: Real =
    Real::from_inner(RealImpl::from_bits(1_073_741_824));

/// 1.0 / 5.0
pub const FIFTH: Real =
    Real::from_inner(RealImpl::from_bits(858_993_459));
