//! The page layout of the figures of the plotting tools (`s_plot`, `laser_plot`, `milling_plot`): panels aligned
//! on a page, their titles, labels and legends, for the PDF and for gnuplot's window
use crate::hwa;

/// The page of a figure of `panels` panels, all aligned (the same edges in each column): a title
/// above each one, room below for the tick and axis labels, on the left for the y label and on the
/// right for the legend, outside, where it never covers the curves.
///
/// The room for the text is fixed in points (it does not shrink with the page), so the panels
/// get whatever is left. Two pages:
/// * the PDF: one column, its height growing with the panels (2.3 in each), 9 pt text;
/// * the window (gnuplot's interactive terminal): `S_PLOT_WINDOW=<width>x<height>` pixels
///   (1600x900 by default), 9 pt text and, with more than three panels, two columns, so that a
///   figure fits a screen without squeezing its panels.
///
/// The panel titles are wrapped to the width of their panel (two lines at most in the narrow
/// columns of a window, the room above every panel of the row: they stay aligned)
pub(crate) struct PlotLayout {
    panels: usize,
    columns: usize,
    /// Whether the panels have a legend (room on the right)
    legend: bool,
    /// Size of the page, in its units (points for the PDF, pixels for the window)
    width: f32,
    height: f32,
    /// Units of the page per point of text
    scale: f32,
}

impl PlotLayout {
    /// The title of the figure (two lines)
    pub(crate) const TITLE_PT: f32 = 40.0;
    /// Above each panel: its title (one line), and each other line of it
    pub(crate) const ABOVE_PT: f32 = 22.0;
    pub(crate) const LINE_PT: f32 = 11.0;
    /// Mean width of a character of the 9 pt text (sans serif), to wrap the titles
    pub(crate) const CHAR_PT: f32 = 4.8;
    /// Below each panel: the tick labels and the axis label
    pub(crate) const BELOW_PT: f32 = 35.0;
    /// Left of each panel: the tick labels and the (rotated) y label
    pub(crate) const LEFT_PT: f32 = 60.0;
    /// Right of each panel: the legend, or a margin without legend
    pub(crate) const LEGEND_PT: f32 = 90.0;
    pub(crate) const RIGHT_PT: f32 = 20.0;
    /// Width (pt) and height of a panel (pt) of the PDF
    pub(crate) const PDF_WIDTH_PT: f32 = 792.0;
    pub(crate) const PDF_PANEL_PT: f32 = 166.0;
    /// Pixels of the window per point of text (gnuplot's interactive terminals render ~96 dpi)
    #[cfg(not(test))]
    pub(crate) const WINDOW_PX_PER_PT: f32 = 1.33;

    pub(crate) fn pdf(panels: usize, legend: bool) -> Self {
        let panels = panels.max(1);
        Self {
            panels,
            columns: 1,
            legend,
            width: Self::PDF_WIDTH_PT,
            height: Self::TITLE_PT + panels as f32 * Self::PDF_PANEL_PT,
            scale: 1.0,
        }
    }

    #[cfg(not(test))]
    pub(crate) fn window(panels: usize, legend: bool) -> Self {
        let (width, height) = std::env::var("S_PLOT_WINDOW")
            .or_else(|_| std::env::var("LASER_PLOT_WINDOW"))
            .or_else(|_| std::env::var("MILLING_PLOT_WINDOW"))
            .ok()
            .and_then(|v| {
                let (w, h) = v.split_once('x')?;
                Some((w.trim().parse::<f32>().ok()?, h.trim().parse::<f32>().ok()?))
            })
            .filter(|(w, h)| *w >= 400.0 && *h >= 300.0)
            .unwrap_or((1600.0, 900.0));
        let panels = panels.max(1);
        Self {
            panels,
            columns: if panels > 3 { 2 } else { 1 },
            legend,
            width,
            height,
            scale: Self::WINDOW_PX_PER_PT,
        }
    }

    pub(crate) fn columns(&self) -> usize {
        self.columns
    }

    pub(crate) fn rows(&self) -> usize {
        self.panels.div_ceil(self.columns)
    }

    /// Lines of the panel titles: two in the narrow columns of a window
    pub(crate) fn title_lines(&self) -> usize {
        if self.columns > 1 { 2 } else { 1 }
    }

    /// `text` wrapped at its spaces into lines of `max_chars` at most, and `max_lines` (the last one
    /// cut with an ellipsis if it does not fit)
    pub(crate) fn wrap(text: &str, max_chars: usize, max_lines: usize) -> String {
        let max_chars = max_chars.max(8);
        let mut lines: Vec<String> = Vec::new();
        let mut line = String::new();
        for word in text.split(' ') {
            if !line.is_empty() && line.chars().count() + 1 + word.chars().count() > max_chars {
                lines.push(core::mem::take(&mut line));
            }
            if !line.is_empty() {
                line.push(' ');
            }
            line.push_str(word);
        }
        lines.push(line);
        if lines.len() > max_lines {
            let rest = lines.split_off(max_lines.max(1) - 1).join(" ");
            let mut last: String = rest.chars().take(max_chars - 1).collect();
            last.push('…');
            lines.push(last);
        }
        lines.join("\n")
    }

    /// Places the panel `index` (row by row), with its title, axis labels, grid and legend
    pub(crate) fn place(&self, panel: &mut gnuplot::Axes2D, index: usize, title: &str, y_label: &str, x_label: &str) {
        use gnuplot::{AlignType::*, AxesCommon, Coordinate::Graph, DashType, LegendOption, MarginSide::*, PlotOption};
        let (row, column) = (index / self.columns, index % self.columns);
        let title_h = Self::TITLE_PT * self.scale;
        let panel_h = (self.height - title_h) / self.rows() as f32;
        let column_w = self.width / self.columns as f32;
        let right = match self.legend {
            true => Self::LEGEND_PT,
            false => Self::RIGHT_PT,
        };
        // The title, within the width of the panel
        let width_pt = column_w / self.scale - Self::LEFT_PT - right;
        let title = Self::wrap(title, (width_pt / Self::CHAR_PT) as usize, self.title_lines());
        let above = Self::ABOVE_PT + (self.title_lines() - 1) as f32 * Self::LINE_PT;
        panel
            .set_margins(&[
                MarginLeft((column as f32 * column_w + Self::LEFT_PT * self.scale) / self.width),
                MarginRight(((column + 1) as f32 * column_w - right * self.scale) / self.width),
                MarginTop(1.0 - (title_h + row as f32 * panel_h + above * self.scale) / self.height),
                MarginBottom(1.0 - (title_h + (row + 1) as f32 * panel_h - Self::BELOW_PT * self.scale) / self.height),
            ])
            .set_title(&title, &[])
            .set_y_label(y_label, &[])
            .set_x_label(x_label, &[])
            .set_legend(Graph(1.01), Graph(1.0), &[LegendOption::Placement(AlignLeft, AlignTop)], &[])
            .set_grid_options(false, &[PlotOption::Color("gray85".into()), PlotOption::LineStyle(DashType::Dot)])
            .set_x_grid(true)
            .set_y_grid(true);
    }

    /// Height (pt) of the plot area of the panels
    pub(crate) fn plot_height_pt(&self) -> f32 {
        let panel_h = (self.height - Self::TITLE_PT * self.scale) / self.rows() as f32;
        let above = Self::ABOVE_PT + (self.title_lines() - 1) as f32 * Self::LINE_PT;
        panel_h / self.scale - above - Self::BELOW_PT
    }

    /// Sets the y range of a panel, with as many tick labels as its height holds (one every 18 pt
    /// at most, at a 1, 2 or 5 step): gnuplot chooses them from the range only, and in a short
    /// panel they overlap
    pub(crate) fn y_range(&self, panel: &mut gnuplot::Axes2D, lo: f64, hi: f64) {
        use gnuplot::{AutoOption::Fix, AxesCommon};
        let max_ticks = ((self.plot_height_pt() / 18.0) as usize).max(2);
        let span = (hi - lo).abs();
        panel.set_y_range(Fix(lo), Fix(hi));
        if !(span > 0.0) {
            return;
        }
        let magnitude = 10f64.powf((span / max_ticks as f64).log10().floor());
        let step = [1.0, 2.0, 5.0, 10.0, 20.0]
            .iter()
            .map(|m| m * magnitude)
            .find(|step| span / step <= max_ticks as f64)
            .unwrap_or(span);
        panel.set_y_ticks(Some((Fix(step), 0)), &[], &[]);
    }

    /// Saves the figure that `build` makes for a page as a PDF, and shows it in a window (unless
    /// `S_PLOT_NO_SHOW`), each one laid out for its own page
    pub(crate) fn output(build: impl Fn(&PlotLayout) -> gnuplot::Figure, panels: usize, legend: bool, pdf: &str) {
        let page = Self::pdf(panels, legend);
        let mut figure = build(&page);
        figure.set_terminal(
            &format!("pdfcairo size {}in,{}in font ',9'", page.width / 72.0, page.height / 72.0),
            pdf,
        );
        if let Err(_err) = figure.show() {
            hwa::error!("Unable to save {}: {:?}", pdf, _err)
        }
        // S_PLOT_NO_SHOW: only the files (batch runs, e.g. tuning sweeps)
        #[cfg(not(test))]
        if show_windows() {
            let window = Self::window(panels, legend);
            let mut figure = build(&window);
            // The interactive terminal of this gnuplot, at the size of the layout
            figure.set_pre_commands(&format!(
                "eval sprintf(\"set terminal %s size {},{} font ',9'\", GPVAL_TERM)",
                window.width, window.height
            ));
            if let Err(_err) = figure.show_and_keep_running() {
                hwa::error!("Unable to show plot: {:?}", _err)
            }
        }
    }
}

/// Whether the figures are also shown in a window (gnuplot's interactive terminal): not with
/// `S_PLOT_NO_SHOW` (`s_plot`), `LASER_PLOT_NO_SHOW` (`laser_plot`) or `MILLING_PLOT_NO_SHOW`
/// (`milling_plot`), only the files (batch runs)
#[allow(unused)]
pub(crate) fn show_windows() -> bool {
    ["S_PLOT_NO_SHOW", "LASER_PLOT_NO_SHOW", "MILLING_PLOT_NO_SHOW"]
        .iter()
        .all(|name| std::env::var(name).is_err())
}
