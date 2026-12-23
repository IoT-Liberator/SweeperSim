// SPDX-License-Identifier: Apache-2.0
// Feed a recording's inputs to new builds of the libraries, in the recorded
// order, and find the first output that differs. Open loop: the world does
// not react to what the new build commands.
use super::Plugin;
use crate::sil::firmware::Loaded;
use sweepersim_firmware::recording::{self as firmware_recording, Recording};
use crate::sil::codec::{show, Fields, Type};
use sweepersim_sil::{self as abi, io as io_abi, v2};
use sweepersim_sil::tape::{self, Block, Reader};
use std::{
    fs::File,
    io::BufReader,
    path::{Path, PathBuf},
};

/// The first output that is not what was recorded.
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    pub step: u64,
    pub slot: String,
    pub field: String,
    pub recorded: String,
    pub replayed: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    /// Steps fed to the libraries.
    pub steps: u64,
    /// Outputs compared.
    pub compared: u64,
    pub first: Option<Difference>,
    pub header: Vec<(String, String)>,
    /// Things that limit what the answer means.
    pub warnings: Vec<String>,
}

/// Every struct read this way holds only integers and floats, so any bytes
/// of its size are a value of it.
fn plain<T: Copy>(block: &Block) -> Result<T, String> {
    if block.bytes.len() != std::mem::size_of::<T>() {
        return Err(format!("step {}: a block of kind {} has {} bytes", block.step, block.kind, block.bytes.len()));
    }
    // SAFETY: the length was checked and T is plain data (see above).
    Ok(unsafe { std::ptr::read_unaligned(block.bytes.as_ptr().cast::<T>()) })
}

fn differ(step: u64, slot: &str, recorded: &[u8], fields: &Fields) -> Option<Difference> {
    let offset = (0..recorded.len().max(fields.bytes.len())).find(|&i| recorded.get(i) != fields.bytes.get(i))?;
    let (name, at, length, kind) = fields
        .names
        .as_ref()
        .and_then(|names| names.iter().find(|(_, at, length, _)| offset >= *at && offset < at + length))
        .cloned()
        .unwrap_or_else(|| ("length".into(), offset, 0, Type::U));
    let part = |bytes: &[u8]| bytes.get(at..at + length).map_or_else(|| "none".into(), |b| show(b, kind));
    Some(Difference {
        step,
        slot: slot.into(),
        field: name,
        recorded: part(recorded),
        replayed: part(&fields.bytes),
    })
}

struct Slot {
    path: PathBuf,
    plugin: Option<Plugin>,
    /// What the library answered to the input just read.
    out: Option<v2::Output>,
}

impl Slot {
    fn plugin(&mut self) -> Result<&mut Plugin, String> {
        self.plugin.as_mut().ok_or_else(|| "the recording has no config for this processor".into())
    }
}

/// Replay `recording` into the AP library and, for a two-processor robot, the
/// MCU library. An error means the replay could not be carried out; a
/// difference is a result, not an error.
pub fn replay(recording: &Path, ap: &Path, mcu: Option<&Path>) -> Result<Report, String> {
    let shown = |e: std::io::Error| format!("{}: {e}", recording.display());
    let mut start = [0; 8];
    std::io::Read::read_exact(&mut File::open(recording).map_err(shown)?, &mut start).map_err(shown)?;
    if &start == firmware_recording::MAGIC {
        return replay_firmware(recording, ap, mcu);
    }
    let file = File::open(recording).map_err(shown)?;
    let mut reader = Reader::new(BufReader::new(file)).map_err(shown)?;
    let header = |key: &str| reader.get(key).map(str::to_owned).ok_or_else(|| format!("the recording's header lacks {key}"));
    let want = format!("sil={} io={} v2={}", abi::ABI, io_abi::ABI, v2::ABI);
    let contract = header("contract")?;
    if contract != want {
        return Err(format!("the recording's contract is {contract}, this build speaks {want}"));
    }
    let model: u32 = header("robot_id")?.parse().map_err(|_| "bad robot_id")?;
    let slots_header = header("slots")?;
    // `name:role` of each processor, in the order of the recording's blocks.
    let names: Vec<&str> = slots_header.split(',').filter_map(|slot| slot.split(':').next()).collect();
    let processors = names.len();
    if processors != 1 + usize::from(mcu.is_some()) {
        return Err(format!("this recording has {processors} processor(s); give one library for each"));
    }
    let mut slots: Vec<Slot> = std::iter::once(ap)
        .chain(mcu)
        .map(|p| Slot { path: p.to_path_buf(), plugin: None, out: None })
        .collect();
    let mut warnings = Vec::new();
    if header("from_step")? != "0" {
        warnings.push("the recording starts mid-run: the libraries start fresh, so a stateful core will differ".into());
    }
    let mut report = Report { steps: 0, compared: 0, first: None, header: reader.header.clone(), warnings };
    let mut current = None;
    while let Some(block) = reader.next().map_err(shown)? {
        let index = usize::from(block.slot);
        let slot = slots.get_mut(index).ok_or("a block for a processor the header does not name")?;
        let name = names[index];
        let fail = |e: String| format!("{name} at step {}: {e}", block.step);
        match block.kind {
            tape::CONFIG => {
                let config: v2::Config = plain(&block)?;
                slot.plugin = Some(Plugin::load(&slot.path, &config, model)?);
            }
            tape::STORAGE => {
                if slot.plugin()?.open_storage(&block.bytes, None).map_err(fail)?.is_none() {
                    report.warnings.push("the recorded build had persistent storage; this one takes none".into());
                }
            }
            tape::INPUT => {
                if current != Some(block.step) {
                    current = Some(block.step);
                    report.steps += 1;
                }
                let input: v2::Input = plain(&block)?;
                let plugin = slot.plugin()?;
                if input.flags & v2::LINK != 0 && !plugin.is_v2() {
                    return Err(fail("the recording used the link, which this build does not speak".into()));
                }
                if input.flags & v2::BOARD != 0 && !plugin.has_board() {
                    return Err(fail("the recording gave the board, which this build does not take".into()));
                }
                // Called as soon as its input is read, so that a recording
                // that stops inside a call reproduces what stopped it.
                slot.out = Some(plugin.invoke(&input).map_err(fail)?);
            }
            tape::OUTPUT => {
                let out = slot.out.take().ok_or("an output without an input")?;
                let mut fields = Fields::named();
                fields.output(&out);
                report.compared += 1;
                if let Some(first) = differ(block.step, name, &block.bytes, &fields) {
                    report.first = Some(first);
                    return Ok(report);
                }
            }
            kind => return Err(format!("unknown block kind {kind}")),
        }
    }
    match reader.ended {
        Some(true) => report.warnings.push("the recording was cut short by its size limit".into()),
        None => report.warnings.push("the recording has no end record: its run did not close".into()),
        Some(false) => {}
    }
    Ok(report)
}

/// A recording of firmware: the libraries go to its processors in the order
/// the recording names them, the navigating one first.
fn replay_firmware(path: &Path, ap: &Path, mcu: Option<&Path>) -> Result<Report, String> {
    let recording = Recording::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let processors: Vec<String> = recording.processors().into_iter().map(String::from).collect();
    if processors.len() != 1 + usize::from(mcu.is_some()) {
        return Err(format!("this recording has {} processor(s); give one library for each", processors.len()));
    }
    let libraries = std::iter::once(ap).chain(mcu).map(Loaded::open).collect::<Result<Vec<_>, _>>()?;
    let tables: Vec<_> = libraries.iter().map(|library| Some(&library.table)).collect();
    let header = recording.header().to_vec();
    let mut warnings = Vec::new();
    if recording.get("from_step").is_some_and(|step| step != "0") {
        warnings.push("the recording starts mid-run: the libraries start fresh, so a stateful core will differ".into());
    }
    let replay = recording.replay(&tables)?;
    match replay.truncated {
        Some(true) => warnings.push("the recording was cut short by its size limit".into()),
        None if replay.difference.is_none() => {
            warnings.push("the recording has no end record: its run did not close".into())
        }
        _ => {}
    }
    let first = replay.difference.map(|d| Difference {
        step: d.step,
        slot: d.processor,
        field: d.what,
        recorded: d.recorded,
        replayed: d.replayed,
    });
    Ok(Report { steps: replay.steps, compared: replay.compared, first, header, warnings })
}

/// The processors a recording of either format names, the navigating one first.
pub fn recorded_processors(path: &Path) -> Option<Vec<String>> {
    if let Ok(recording) = Recording::open(path) {
        return Some(recording.processors().into_iter().map(String::from).collect());
    }
    let reader = Reader::new(BufReader::new(File::open(path).ok()?)).ok()?;
    Some(reader.get("slots")?.split(',').filter_map(|slot| slot.split(':').next().map(String::from)).collect())
}
