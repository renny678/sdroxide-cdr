//! The CDR window: what a China Digital Radio station says about itself, and
//! which of its programmes is being listened to.
//!
//! The row at the top is for tuning one in: how far the decoder has got, so
//! that a station that is there but not playing says *where* it stopped. Below
//! it come the station with its programmes, the analogue one first, and the
//! figures of the signal.

use eframe::egui::{self, Color32, RichText};
use sdroxide_types::{CDR_ATTRIBUTION, CdrService, CdrSound, CdrStatus, Command, Mode};

use crate::app::SdroxideApp;
use crate::i18n::tr;

/// Field labels and anything the reader is not meant to look at first.
fn dim(text: impl Into<String>) -> RichText {
    RichText::new(text).size(9.5).color(crate::theme::gray(110))
}

impl SdroxideApp {
    pub(in crate::app) fn cdr_window(&mut self, ctx: &egui::Context, cmds: &mut Vec<Command>) {
        if !self.show_cdr {
            return;
        }
        let mut open = self.show_cdr;
        let title = tr!("cdr-title");
        let mut tool_st = self.take_tool_state("CDR");
        let tool_child = crate::app::undocked::ChildWindow::own(self);
        let resp = crate::app::undocked::tool_window(
            ctx,
            crate::app::undocked::ToolWindow::new("CDR", &title, [440.0, 380.0]),
            &mut tool_st,
            tool_child,
            &mut open,
            |ui| {
                let mut picked = Vec::new();
                reception(ui, self.state.rx[0].mode, self.cdr.as_ref(), &mut picked);
                attribution(ui);
                picked
            },
        );
        self.put_tool_state("CDR", tool_st);
        if let Some(c) = resp {
            cmds.extend(c);
        }
        self.show_cdr = open;
    }
}

/// Everything the window says about the reception itself.
fn reception(ui: &mut egui::Ui, mode: Mode, status: Option<&CdrStatus>, cmds: &mut Vec<Command>) {
    // What was last received in the mode is not what is received now.
    if mode != Mode::Cdr {
        ui.label(dim(tr!("cdr-not-cdr-set-mode")));
        return;
    }
    let Some(d) = status else {
        ui.label(dim(tr!("cdr-waiting-receiver")));
        return;
    };
    if let Some(why) = &d.unavailable {
        ui.label(dim(why));
        return;
    }

    stages(ui, d);
    ui.add_space(8.0);
    // Said without a signal too: the add-on can be put in place before there is
    // anything to hear.
    if let Some(notice) = sound_notice(&d.sound) {
        ui.label(RichText::new(notice).size(11.0).color(crate::theme::YELLOW()));
        ui.add_space(8.0);
    }
    station(ui, d, cmds);
    if !d.locked {
        // Of a station that was lost, `station` has said so.
        if !d.lost() {
            ui.add_space(8.0);
            ui.label(dim(tr!("cdr-no-signal")));
        }
        return;
    }
    ui.add_space(8.0);
    ui.separator();
    ui.add_space(4.0);
    signal(ui, d);
}

/// How far the decoder has got, left to right in the order the stages come.
fn stages(ui: &mut egui::Ui, d: &CdrStatus) {
    let playing = d.sound == CdrSound::Playing;
    let stages = [
        (tr!("cdr-stage-signal"), true, tr!("cdr-stage-signal", "hint")),
        (tr!("cdr-stage-parameters"), d.sys_info, tr!("cdr-stage-parameters", "hint")),
        (tr!("cdr-stage-programmes"), d.multiplex, tr!("cdr-stage-programmes", "hint")),
        (tr!("cdr-stage-sound"), playing, tr!("cdr-stage-sound", "hint")),
    ];
    ui.horizontal_wrapped(|ui| {
        for (label, reached, hint) in stages {
            let on = d.locked && reached;
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                let (rect, _) = ui.allocate_exact_size(egui::vec2(7.0, 7.0), egui::Sense::hover());
                let ink = if on { Color32::from_rgb(90, 200, 120) } else { crate::theme::gray(90) };
                ui.painter().circle_filled(rect.center(), 3.5, ink);
                let ink = crate::theme::gray(if on { 200 } else { 110 });
                ui.label(RichText::new(label).size(9.5).color(ink));
            })
            .response
            .on_hover_text(hint);
            ui.add_space(6.0);
        }
    });
}

/// Why nothing can be heard of a station that is being received, when the
/// reason is on this side.
fn sound_notice(sound: &CdrSound) -> Option<String> {
    match sound {
        CdrSound::Waiting | CdrSound::Playing => None,
        CdrSound::NoDecoder(path) => Some(tr!("cdr-no-decoder", path = path)),
        CdrSound::BadDecoder(why) => Some(tr!("cdr-bad-decoder", why = why)),
    }
}

/// Who is on the air, and what there is to listen to. Nothing at all where there
/// is no station.
fn station(ui: &mut egui::Ui, d: &CdrStatus, cmds: &mut Vec<Command>) {
    if !d.network.is_empty() {
        // Many stations never set it, and send what their equipment came with.
        // So it says whose word it is, or it reads like one of ours.
        ui.label(RichText::new(tr!("cdr-network", name = d.network)).size(12.0))
            .on_hover_text(tr!("cdr-network", "hint"));
    }
    if !d.country.is_empty() {
        ui.label(dim(&d.country));
    }
    if d.unsupported {
        ui.label(dim(tr!("cdr-unsupported")));
    }
    if d.lost() {
        ui.label(RichText::new(tr!("cdr-lost")).size(11.0).color(crate::theme::YELLOW()));
    }

    if d.analogue || d.on_analogue {
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            let chip = crate::chrome::chip(ui, d.on_analogue, tr!("cdr-analogue"))
                .on_hover_text(tr!("cdr-analogue", "hint"));
            if chip.clicked() && !d.on_analogue {
                cmds.push(Command::SetCdrAnalogue);
            }
            ui.label(dim("FM"));
        });
    }
    let mut programmes = 0;
    for s in &d.services {
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            if s.audio {
                // The standard gives a programme a number and no name.
                programmes += 1;
                let on = !d.on_analogue && d.service == Some(s.id);
                let chip = crate::chrome::chip(ui, on, tr!("cdr-programme", n = programmes))
                    .on_hover_text(tr!("cdr-programme", "hint", id = s.label()));
                if chip.clicked() && !on {
                    cmds.push(Command::SetCdrService { id: s.id });
                }
            } else {
                ui.label(dim(tr!("cdr-data-service", id = s.label())));
            }
            ui.label(dim(facts(s)));
        });
        // The broadcaster's own words, whatever they put in them.
        if !s.text.is_empty() {
            ui.label(RichText::new(&s.text).size(11.0));
        }
    }
}

/// What the station says of a service: `64 kbps · 48 kHz · stereo · chi`.
fn facts(s: &CdrService) -> String {
    let mut facts = Vec::new();
    if s.kbps > 0.0 {
        facts.push(format!("{:.0} kbps", s.kbps));
    }
    if s.sample_rate > 0 {
        facts.push(format!("{} kHz", f64::from(s.sample_rate) / 1e3));
    }
    if let Some(channels) = s.channels_label() {
        facts.push(channels.to_string());
    }
    if !s.language.is_empty() {
        facts.push(s.language.clone());
    }
    facts.join(" \u{00b7} ")
}

/// The figures of the signal: how good it is, where it is, and how it is sent.
fn signal(ui: &mut egui::Ui, d: &CdrStatus) {
    let value = |s: String| RichText::new(s).size(11.0);
    egui::Grid::new("cdr-signal").num_columns(4).spacing([14.0, 3.0]).show(ui, |ui| {
        ui.label(dim("SNR"));
        ui.label(value(format!("{:.1} dB", d.snr_db))).on_hover_text(tr!("cdr-snr-hint"));
        ui.label(dim(tr!("cdr-errors")));
        ui.label(value(format!("{} / {}", d.words_bad, d.words)))
            .on_hover_text(tr!("cdr-errors", "hint"));
        ui.end_row();

        ui.label(dim(tr!("cdr-offset")));
        ui.label(value(format!("{:+.0} Hz", d.freq_offset_hz)))
            .on_hover_text(tr!("cdr-offset", "hint"));
        ui.label(dim(tr!("cdr-clock")));
        ui.label(value(format!("{:+.1} ppm", d.clock_ppm))).on_hover_text(tr!("cdr-clock", "hint"));
        ui.end_row();

        if let (Some(modulation), Some(code_rate)) = (d.modulation, d.code_rate) {
            ui.label(dim(tr!("cdr-mode")));
            ui.label(value(format!("{} / {}", d.tx_mode, d.spectrum_mode)))
                .on_hover_text(tr!("cdr-mode", "hint"));
            ui.label(dim(tr!("cdr-coding")));
            ui.label(value(format!("{} {}", modulation.label(), code_rate.label())))
                .on_hover_text(tr!("cdr-coding", "hint"));
            ui.end_row();
        }
    });
}

/// Whose decoder this is. Shown as they are, in every language: the terms it
/// comes under ask for these lines.
fn attribution(ui: &mut egui::Ui) {
    ui.add_space(8.0);
    ui.separator();
    ui.label(dim(CDR_ATTRIBUTION));
}
