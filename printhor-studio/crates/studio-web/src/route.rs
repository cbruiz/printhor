//! Hash routing: every part of the app has an address (`#/parameters/geometry/DEFAULT_WORLD_SIZE_FU/x`)
//! that opens it directly. Hash routes keep the app working from any sub-path of a static host and
//! offline (the service worker always serves the same `index.html`).

use studio_core::layout;

/// The steps of the wizard, in order
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Step {
    Board,
    Purpose,
    Kinematics,
    Features,
    Parameters,
    Review,
    Flash,
    /// Tests and calibrations against the running board (G-code over the serial console)
    Verify,
    /// Calibration prints (first layer, flow, pressure advance, retraction...) streamed to the board
    Tests,
}

impl Step {
    pub const ALL: [Step; 9] = [
        Step::Board,
        Step::Purpose,
        Step::Kinematics,
        Step::Features,
        Step::Parameters,
        Step::Review,
        Step::Flash,
        Step::Verify,
        Step::Tests,
    ];

    /// The steps of the configuration (the first line of the wizard bar); the others come after
    /// the firmware is built ("Finally:")
    pub const CONFIGURE: usize = 6;

    pub fn label(&self) -> String {
        match self {
            Step::Board => t!("Board"),
            Step::Purpose => t!("Purpose"),
            Step::Kinematics => t!("Kinematics"),
            Step::Features => t!("Tools & features"),
            Step::Parameters => t!("Parameters"),
            Step::Review => t!("Review & build"),
            Step::Flash => t!("Flash"),
            Step::Verify => t!("Verify and adjust"),
            Step::Tests => t!("Calibration tests"),
        }
    }

    /// The route segment
    pub fn id(&self) -> &'static str {
        match self {
            Step::Board => "board",
            Step::Purpose => "purpose",
            Step::Kinematics => "kinematics",
            Step::Features => "features",
            Step::Parameters => "parameters",
            Step::Review => "review",
            Step::Flash => "flash",
            Step::Verify => "verify",
            Step::Tests => "tests",
        }
    }

    pub fn from_id(id: &str) -> Option<Step> {
        Step::ALL.into_iter().find(|s| s.id() == id)
    }

    pub fn index(&self) -> usize {
        Step::ALL.iter().position(|s| s == self).unwrap_or(0)
    }

    pub fn next(&self) -> Option<Step> {
        Step::ALL.get(self.index() + 1).copied()
    }

    /// What the step needs decided first
    pub fn needs(&self) -> Need {
        match self {
            Step::Board => Need::Nothing,
            Step::Purpose => Need::Board,
            _ => Need::Purpose,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Need {
    Nothing,
    Board,
    Purpose,
}

/// An address in the app: a step, and optionally a section of its page (a panel, a feature group),
/// an item in it (a parameter) and an axis (a column of a matrix)
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Route {
    pub step: Step,
    pub section: Option<String>,
    pub item: Option<String>,
    pub axis: Option<String>,
}

impl Route {
    pub fn step(step: Step) -> Route {
        Route { step, section: None, item: None, axis: None }
    }

    pub fn section(step: Step, section: &str) -> Route {
        Route { step, section: Some(section.to_string()), item: None, axis: None }
    }

    /// The input of a parameter, in its panel (and the column of an axis)
    pub fn param(name: &str, axis: Option<&str>) -> Route {
        Route {
            step: Step::Parameters,
            section: Some(layout::panel_of(name).id.to_string()),
            item: Some(name.to_string()),
            axis: axis.map(str::to_string),
        }
    }

    /// Parses `#/step/section/item/axis` (anything unknown: the board step)
    pub fn parse(hash: &str) -> Route {
        let path = hash.trim_start_matches('#').trim_start_matches('/');
        let mut parts = path.split('/').filter(|s| !s.is_empty()).map(decode);
        let Some(step) = parts.next().as_deref().and_then(Step::from_id) else { return Route::step(Step::Board) };
        Route { step, section: parts.next(), item: parts.next(), axis: parts.next() }
    }

    /// The `href` of the route (`#/...`)
    pub fn href(&self) -> String {
        let mut out = format!("#/{}", self.step.id());
        for part in [&self.section, &self.item, &self.axis].into_iter().flatten() {
            out.push('/');
            out.push_str(&encode(part));
        }
        out
    }

    /// The element ids to scroll to, most specific first
    pub fn targets(&self) -> Vec<String> {
        let mut ids = Vec::new();
        if let Some(item) = &self.item {
            if let Some(axis) = &self.axis {
                ids.push(format!("param-{item}-{axis}"));
            }
            ids.push(format!("param-{item}"));
            ids.push(format!("feature-{item}"));
            ids.push(format!("glossary-{item}"));
        }
        if let Some(section) = &self.section {
            ids.push(format!("section-{section}"));
        }
        ids
    }
}

/// Route segments are identifiers (ids, parameter names, axes): only a few characters need escaping
fn encode(text: &str) -> String {
    text.chars()
        .map(|c| match c {
            'a'..='z' | 'A'..='Z' | '0'..='9' | '-' | '_' | '.' => c.to_string(),
            other => {
                let mut buf = [0u8; 4];
                other.encode_utf8(&mut buf).bytes().map(|b| format!("%{b:02X}")).collect()
            }
        })
        .collect()
}

fn decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%'
            && i + 2 < bytes.len()
            && let Ok(b) = u8::from_str_radix(&text[i + 1..i + 3], 16)
        {
            out.push(b);
            i += 3;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn routes_round_trip() {
        for hash in ["#/board", "#/purpose", "#/features/tools", "#/parameters/geometry/DEFAULT_WORLD_SIZE_FU/x", "#/review/checks"] {
            assert_eq!(Route::parse(hash).href(), hash);
        }
    }

    #[test]
    fn unknown_or_empty_routes_open_the_board() {
        assert_eq!(Route::parse(""), Route::step(Step::Board));
        assert_eq!(Route::parse("#/"), Route::step(Step::Board));
        assert_eq!(Route::parse("#/nowhere/else"), Route::step(Step::Board));
    }

    #[test]
    fn a_parameter_route_names_its_panel_and_targets() {
        let route = Route::param("X_HOME_TO_MAX", Some("x"));
        assert_eq!(route.href(), "#/parameters/homing/X_HOME_TO_MAX/x");
        assert_eq!(route.targets(), vec!["param-X_HOME_TO_MAX-x", "param-X_HOME_TO_MAX", "feature-X_HOME_TO_MAX", "glossary-X_HOME_TO_MAX", "section-homing"]);
        assert_eq!(Route::section(Step::Features, "tools").targets(), vec!["section-tools"]);
        assert!(Route::step(Step::Review).targets().is_empty());
    }

    #[test]
    fn segments_are_escaped() {
        let route = Route { step: Step::Parameters, section: Some("a b/c".into()), item: None, axis: None };
        assert_eq!(route.href(), "#/parameters/a%20b%2Fc");
        assert_eq!(Route::parse(&route.href()), route);
    }

    #[test]
    fn steps_need_the_earlier_decisions() {
        assert_eq!(Step::Board.needs(), Need::Nothing);
        assert_eq!(Step::Purpose.needs(), Need::Board);
        assert!(Step::ALL[2..].iter().all(|s| s.needs() == Need::Purpose));
        assert_eq!(Step::Parameters.next(), Some(Step::Review));
        assert_eq!(Step::Flash.next(), Some(Step::Verify));
        assert_eq!(Step::Verify.next(), Some(Step::Tests));
        assert_eq!(Step::ALL.last().and_then(Step::next), None);
    }
}
