//! The encoder against its decoder (the host replica): every step of every period at the start
//! of its period, once; the lengths; the events; the DIR pins between the steps
use super::*;
use std::vec::Vec;

const LEN: usize = 16;

/// The MKS Robin Nano layout: 168 MHz, a tick of 200 kHz; X and Y on GPIOE, Z on GPIOB, E on
/// GPIOD (and their DIR pins: X PE2, Y PB9, Z PB4, E PD3)
struct MksLike<const EDGE: bool>;

impl<const EDGE: bool> BsrrLayout for MksLike<EDGE> {
    const MODE: StepPulseMode = match EDGE {
        true => StepPulseMode::Edge,
        false => StepPulseMode::Pulsed,
    };
    const TICK_CLOCKS: u32 = 840;
    const PULSE_CLOCKS: u32 = 336;
    const EVENT_OFFSET: u32 = 400;
    const MIN_CLOCKS: u32 = 100;
    const DIR_HOLD_CLOCKS: u32 = 100;
    const DIR_SETUP_CLOCKS: u32 = 100;
    const LEAD_CLOCKS: u32 = 1700;
    const MASTER: [Ccr; 4] = [Ccr::Const(1), Ccr::Const(2), Ccr::Const(3), Ccr::Event];
    const PORT_CCR: &'static [usize] = &[0, 1, 2];
    const STEP_PINS: &'static [[u16; 16]] = &[nibble_table([-1, 3, 0, -1]), nibble_table([-1, -1, -1, 5]), nibble_table([6, -1, -1, -1])];
    const DIR_PINS: &'static [[u16; 16]] = &[nibble_table([-1, 2, -1, -1]), nibble_table([-1, -1, 9, 4]), nibble_table([3, -1, -1, -1])];
}

/// A step, a direction change or an event, as played: (clock, what)
#[derive(Debug, PartialEq, Clone, Copy)]
enum Played {
    Step(u16),
    Dir(u16, u16),
    Event,
}

/// Encodes `periods` and plays them: what happens, when (clocks from the start), and the lengths of
/// the entries. The event of a flagged period goes, as the renderer places it, in its first entry
/// longer than [TrainEncoder::EVENT_OFFSET] (or its last)
fn play<E: TrainEncoder>(mut encoder: E, periods: &[(Period, bool)]) -> (Vec<(u64, Played)>, Vec<u32>) {
    let mut ring = E::RING;
    let mut replay = E::Replay::default();
    let (mut index, mut now) = (0u32, 0u64);
    let (mut out, mut lengths) = (Vec::new(), Vec::new());
    for (period, event) in periods {
        let mut period = *period;
        let mut pending = *event;
        let predicted = encoder.event_at(&period);
        assert!(period.clocks >= encoder.min_clocks(&period), "{period:?}: shorter than its minimum");
        let start = now;
        loop {
            let clocks = encoder.entry_clocks(&period);
            let place = pending && (clocks > E::EVENT_OFFSET || clocks == period.clocks);
            pending &= !place;
            let done = encoder.encode(&mut ring, index, &mut period, place);
            let view = E::decode(&mut replay, &ring, index);
            if view.steps != 0 {
                out.push((now + view.step_at as u64, Played::Step(view.steps)));
            }
            if view.dir_mask != 0 {
                out.push((now + view.dir_at as u64, Played::Dir(view.dir_mask, view.dir_high)));
            }
            if let Some(at) = view.event_at {
                assert_eq!(now + at as u64, start + predicted as u64, "the event where event_at says");
                out.push((now + at as u64, Played::Event));
            }
            lengths.push(view.clocks);
            now += view.clocks as u64;
            index += 1;
            if done {
                break;
            }
        }
    }
    (out, lengths)
}

/// Periods of every kind: one tick, several, longer than a timer period, every motor, none
fn periods(tick: u32) -> Vec<(Period, bool)> {
    let all = motor::E | motor::X | motor::Y | motor::Z;
    let mut v = Vec::new();
    for (k, clocks) in [tick, 3 * tick, 70_000, 200_000, tick, 65_536, 65_535 + 50].into_iter().enumerate() {
        let steps = [motor::X, all, motor::E | motor::Y, 0, motor::Z, motor::Y, all][k];
        v.push((
            Period {
                steps,
                clocks,
                ..Period::default()
            },
            k % 3 == 1,
        ));
    }
    v
}

/// The start of each period (clocks)
fn starts(periods: &[(Period, bool)]) -> Vec<u64> {
    let mut t = 0u64;
    periods
        .iter()
        .map(|(p, _)| {
            let start = t;
            t += p.clocks as u64;
            start
        })
        .collect()
}

#[test]
fn nibble_tables_map_the_motors_to_their_pins() {
    let t = nibble_table([3, 13, 10, 0]);
    assert_eq!(t[nibble(motor::E)], 1 << 3);
    assert_eq!(t[nibble(motor::X | motor::Z)], (1 << 13) | 1);
    assert_eq!(t[15], (1 << 3) | (1 << 13) | (1 << 10) | 1);
    assert_eq!(nibble_table([-1, 2, -1, -1])[nibble(motor::Y)], 0);
}

#[test]
fn long_periods_are_split_never_leaving_a_short_entry() {
    assert_eq!(chunk(1000, 64), 1000);
    assert_eq!(chunk(MAX_CLOCKS, 64), MAX_CLOCKS);
    assert_eq!(chunk(MAX_CLOCKS + 10, 64), MAX_CLOCKS + 10 - 64);
    assert_eq!(chunk(MAX_CLOCKS + 64, 64), MAX_CLOCKS);
}

#[test]
fn the_bsrr_encoder_plays_every_step_at_the_start_of_its_period() {
    for edge in [false, true] {
        let ps = periods(840);
        let (played, lengths) = match edge {
            false => play(BsrrEncoder::<MksLike<false>, LEN, 3>::new(), &ps),
            true => play(BsrrEncoder::<MksLike<true>, LEN, 3>::new(), &ps),
        };
        // The ports are written at their compares (1 to 3): each motor at the one of its port
        let steps: Vec<(u64, u16)> = played
            .iter()
            .filter_map(|(t, p)| match p {
                Played::Step(s) => Some((*t, *s)),
                _ => None,
            })
            .collect();
        let expected: Vec<u16> = ps.iter().filter(|(p, _)| p.steps != 0).map(|(p, _)| p.steps).collect();
        assert_eq!(steps.iter().map(|(_, s)| *s).collect::<Vec<_>>(), expected);
        for ((t, _), start) in steps.iter().zip(starts(&ps).iter().zip(ps.iter()).filter(|(_, (p, _))| p.steps != 0).map(|(s, _)| *s)) {
            assert!(*t >= start + 1 && *t <= start + 3, "a step at {t}, its period at {start}");
        }
        // The events after the pulse (pulsed: in the entry after it)
        let offset = match edge {
            true => 400,
            false => 336 + 400,
        };
        let events: Vec<u64> = played.iter().filter(|(_, p)| *p == Played::Event).map(|(t, _)| *t).collect();
        let starts_ev: Vec<u64> = starts(&ps).into_iter().zip(ps.iter()).filter(|(_, (_, e))| *e).map(|(t, (p, _))| t + if p.steps != 0 { offset } else { 400 }).collect();
        assert_eq!(events, starts_ev);
        assert_eq!(lengths.iter().map(|c| *c as u64).sum::<u64>(), ps.iter().map(|(p, _)| p.clocks as u64).sum::<u64>());
        assert!(lengths.iter().all(|c| *c >= 100 && *c <= MAX_CLOCKS), "{lengths:?}");
    }
}

#[test]
fn the_bsrr_pulses_end_after_their_width() {
    let mut encoder = BsrrEncoder::<MksLike<false>, LEN, 3>::new();
    let mut ring = BsrrEncoder::<MksLike<false>, LEN, 3>::RING;
    let mut replay = BsrrReplay::<3>::default();
    let mut period = Period {
        steps: motor::E | motor::X | motor::Y | motor::Z,
        clocks: 840,
        ..Period::default()
    };
    assert!(!encoder.encode(&mut ring, 0, &mut period, false));
    let head = BsrrEncoder::<MksLike<false>, LEN, 3>::decode(&mut replay, &ring, 0);
    assert_eq!((head.clocks, head.steps), (336, period_steps()));
    assert_eq!(replay.odr, [(1 << 3) | 1, 1 << 5, 1 << 6]);
    assert!(encoder.encode(&mut ring, 1, &mut period, false));
    let tail = BsrrEncoder::<MksLike<false>, LEN, 3>::decode(&mut replay, &ring, 1);
    assert_eq!((tail.clocks, tail.steps), (840 - 336, 0));
    assert_eq!(replay.odr, [0, 0, 0]);
}

fn period_steps() -> u16 {
    motor::E | motor::X | motor::Y | motor::Z
}

#[test]
fn the_bsrr_directions_change_between_the_steps() {
    for edge in [false, true] {
        let ps = [
            (
                Period {
                    steps: motor::X | motor::E,
                    clocks: 840,
                    dir_mask: motor::X | motor::Y | motor::E,
                    dir_high: motor::X,
                },
                false,
            ),
            (
                Period {
                    steps: motor::X | motor::Y,
                    clocks: 840,
                    ..Period::default()
                },
                false,
            ),
        ];
        let (played, _) = match edge {
            false => play(BsrrEncoder::<MksLike<false>, LEN, 3>::new(), &ps),
            true => play(BsrrEncoder::<MksLike<true>, LEN, 3>::new(), &ps),
        };
        let dir = played.iter().find_map(|(t, p)| matches!(p, Played::Dir(..)).then_some((*t, *p)));
        // X high (forward): the others (Y, E) low. Y and E were low already: only X changes
        let (at, what) = dir.expect("a direction change");
        assert_eq!(what, Played::Dir(motor::X, motor::X));
        let hold = match edge {
            true => 100,
            false => 336,
        };
        assert!((hold..840 - 100).contains(&at), "the DIR pins at {at}");
    }
}

#[test]
fn the_bsrr_edge_levels_follow_the_pins() {
    let mut encoder = BsrrEncoder::<MksLike<true>, LEN, 3>::new();
    encoder.sync_levels([0xFFFF, 0xFFFF, 0]);
    let mut ring = BsrrEncoder::<MksLike<true>, LEN, 3>::RING;
    let mut period = Period {
        steps: motor::X | motor::E,
        clocks: 840,
        ..Period::default()
    };
    encoder.encode(&mut ring, 0, &mut period, false);
    // X high: reset; E low: set
    assert_eq!(ring.ports[0][0], (1 << 3) << 16);
    assert_eq!(ring.ports[2][0], 1 << 6);
}
