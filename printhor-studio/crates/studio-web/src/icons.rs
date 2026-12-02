//! Small line pictograms of the purposes and the kinematics (inline SVG, `currentColor`)

use leptos::prelude::*;
use studio_core::machine::{Kinematics, Purpose};

pub fn purpose_icon(purpose: Purpose) -> impl IntoView {
    let body = match purpose {
        Purpose::Fdm => view! {
            <g>
                <rect x="22" y="4" width="20" height="10" rx="1.5" />
                <rect x="26" y="14" width="12" height="7" />
                <path d="M28 21 L32 28 L36 21" />
                <path class="accent" d="M10 40 H54 M14 36 H50 M18 32 H46" />
                <path d="M6 44 H58" />
            </g>
        }
        .into_any(),
        Purpose::Cnc => view! {
            <g>
                <rect x="24" y="2" width="16" height="16" rx="2" />
                <rect x="27" y="18" width="10" height="5" />
                <path d="M31 23 V33 M33 23 V33" />
                <path class="accent" d="M24 34 l3 -2 m10 2 l-3 -2" />
                <path d="M6 36 H58 V44 H6 Z" />
                <path d="M28 36 q4 -3 8 0" />
            </g>
        }
        .into_any(),
        Purpose::Laser => view! {
            <g>
                <rect x="22" y="4" width="20" height="14" rx="2" />
                <path d="M28 18 H36 V22 H28 Z" />
                <path class="accent" d="M32 22 V38" stroke-dasharray="3 2" />
                <circle class="accent" cx="32" cy="39" r="2.5" />
                <path d="M6 42 H58" />
                <path class="accent" d="M14 42 l4 -2 l4 2 l4 -2 l4 2" />
            </g>
        }
        .into_any(),
        Purpose::RobotArm => view! {
            <g>
                <path d="M16 44 H36 V38 H16 Z" />
                <path d="M26 38 L22 22 L38 12 L46 20" />
                <circle cx="22" cy="22" r="2.2" />
                <circle cx="38" cy="12" r="2.2" />
                <path class="accent" d="M46 20 l4 -2 m-4 2 l2 4" />
                <path d="M6 44 H58" />
            </g>
        }
        .into_any(),
        Purpose::Robot => view! {
            <g>
                <rect x="18" y="14" width="28" height="10" rx="3" />
                <path d="M20 24 L12 30 L14 42 M44 24 L52 30 L50 42" />
                <path class="accent" d="M26 24 L22 32 L24 42 M38 24 L42 32 L40 42" />
                <circle cx="12" cy="30" r="1.8" />
                <circle cx="52" cy="30" r="1.8" />
                <path d="M6 44 H58" />
            </g>
        }
        .into_any(),
    };
    view! {
        <svg class="pictogram" viewBox="0 0 64 48" width="64" height="48">
            {body}
        </svg>
    }
}

pub fn kinematics_icon(kinematics: Kinematics) -> impl IntoView {
    let body = match kinematics {
        Kinematics::Cartesian => view! {
            <g>
                <path d="M10 42 V8 M54 42 V8 M10 8 H54" />
                <path d="M10 24 H54" />
                <rect class="accent" x="28" y="20" width="8" height="8" />
                <path d="M4 44 H60" />
                <path class="accent" d="M40 36 H52 M48 33 l4 3 l-4 3" />
            </g>
        }
        .into_any(),
        Kinematics::CoreXy => view! {
            <g>
                <rect x="8" y="6" width="48" height="36" />
                <path class="accent" d="M8 6 L32 24 L56 42 M56 6 L32 24 L8 42" />
                <rect x="28" y="20" width="8" height="8" />
                <circle cx="8" cy="6" r="2.5" />
                <circle cx="56" cy="6" r="2.5" />
            </g>
        }
        .into_any(),
        Kinematics::Delta => view! {
            <g>
                <path d="M12 44 V4 M32 40 V2 M52 44 V4" />
                <path class="accent" d="M12 16 L30 34 M32 14 L32 33 M52 16 L34 34" />
                <circle cx="32" cy="35" r="3" />
                <ellipse cx="32" cy="42" rx="18" ry="4" />
            </g>
        }
        .into_any(),
        Kinematics::Anthropomorphic => view! {
            <g>
                <circle cx="14" cy="10" r="3" />
                <circle cx="34" cy="16" r="3" />
                <circle cx="44" cy="34" r="3" />
                <path d="M14 10 L34 16 L44 34 L50 44" />
                <path class="accent" d="M8 6 L20 6 M30 22 a8 8 0 0 0 8 -2 M38 40 a8 8 0 0 0 10 -4" />
                <path d="M4 44 H60" />
            </g>
        }
        .into_any(),
    };
    view! {
        <svg class="pictogram" viewBox="0 0 64 48" width="64" height="48">
            {body}
        </svg>
    }
}
