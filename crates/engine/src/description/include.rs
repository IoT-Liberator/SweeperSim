// SPDX-License-Identifier: Apache-2.0
//! One robot of a model: a description that includes the model and changes
//! some of its values, with SDFormat's `<include>` and its parameters. It is
//! resolved where a file is read, into the text one would get by editing the
//! model by hand, so that nothing after knows.
//!
//! What is read of SDFormat: a `<model>` that holds one `<include>` and
//! nothing else, of a model beside or above the file or a built-in one, and in
//! `<experimental:params>` the actions `modify` and `add`. Everything else is
//! an error, so that a unit's file never says more than the robot gets.

use super::selection::{built_in_ids, key, BUILT_INS};
use roxmltree::{Document, Node};
use std::{
    collections::BTreeMap,
    ops::Range,
    path::{Component, Path, PathBuf},
};
use sweepersim_error::Error;

const SIM: &str = "urn:iot-liberator:sim";
const EXPERIMENTAL: &str = "http://sdformat.org/schemas/experimental";
/// What a changed value may carry about itself, for a program that keeps a
/// robot's calibration. The simulation does not read it.
const NOTES: [&str; 3] = ["tolerance", "uncertainty", "source"];
/// No description nests this deep.
const DEEPEST: usize = 32;

/// Where the model of a unit's file is, for what lies beside it.
#[derive(Debug, PartialEq)]
pub(crate) enum Base {
    /// The folder of the included file.
    Folder(PathBuf),
    /// The directory under `robots/` of a built-in model.
    BuiltIn(&'static str),
}

/// One value that a unit's file changes. `from` is none for an added one.
#[derive(Debug, PartialEq)]
pub(crate) struct Change {
    pub(crate) path: String,
    pub(crate) from: Option<String>,
    pub(crate) to: String,
}

#[derive(Debug)]
pub(crate) struct Resolved {
    pub(crate) text: String,
    pub(crate) base: Option<Base>,
    pub(crate) changes: Vec<Change>,
}

fn damaged(path: &str, what: impl std::fmt::Display) -> Error {
    Error::damaged(format!("{path}: {what}"))
}

fn elements<'a, 'input>(node: Node<'a, 'input>) -> impl Iterator<Item = Node<'a, 'input>> {
    node.children().filter(Node::is_element)
}

fn is(node: &Node, tag: &str) -> bool {
    node.tag_name().namespace().is_none() && node.tag_name().name() == tag
}

/// An element as an error path names it.
fn label(node: Node) -> String {
    let prefix = match node.tag_name().namespace() {
        Some(SIM) => "sim:",
        Some(EXPERIMENTAL) => "experimental:",
        _ => "",
    };
    let tag = format!("{prefix}{}", node.tag_name().name());
    match node.attribute("name") {
        Some(name) => format!("{tag} {name}"),
        None => tag,
    }
}

/// The description that the file `file` with the text `text` stands for: the
/// text itself, unless it includes a model. A text that is not XML is left for
/// the reader of descriptions to refuse.
pub(crate) fn resolve(text: &str, file: Option<&Path>) -> Result<Resolved, Error> {
    let same = || Resolved {
        text: text.into(),
        base: None,
        changes: Vec::new(),
    };
    let Ok(document) = Document::parse(text) else {
        return Ok(same());
    };
    let root = document.root_element();
    if elements(root).any(|n| is(&n, "include")) {
        return Err(damaged("include", "only inside a model"));
    }
    let includes = |model: Node| elements(model).any(|n| is(&n, "include"));
    let Some(model) = elements(root).find(|n| is(n, "model") && includes(*n)) else {
        return Ok(same());
    };
    if let Some(other) = elements(root).find(|n| *n != model) {
        return Err(damaged(
            &label(other),
            "nothing may stand beside a model that includes another",
        ));
    }
    let mut include = None;
    for child in elements(model) {
        if !is(&child, "include") || include.replace(child).is_some() {
            return Err(damaged(
                &format!("model/{}", label(child)),
                "a model that includes another holds that one include and nothing else",
            ));
        }
    }
    let include = include.expect("found above");
    let (mut uri, mut params) = (None, None);
    for child in elements(include) {
        let slot = if is(&child, "uri") {
            &mut uri
        } else if child.tag_name() == (EXPERIMENTAL, "params").into() {
            &mut params
        } else {
            let path = format!("model/include/{}", label(child));
            return Err(damaged(
                &path,
                "only uri and experimental:params are read here",
            ));
        };
        if slot.replace(child).is_some() {
            return Err(damaged(
                &format!("model/include/{}", label(child)),
                "given twice",
            ));
        }
    }
    let uri = uri
        .and_then(|u| u.text())
        .map(str::trim)
        .filter(|u| !u.is_empty())
        .ok_or_else(|| damaged("model/include/uri", "missing"))?;
    let (included, base) = fetch(uri, file)?;
    let base_document = Document::parse(&included).map_err(|e| damaged(uri, &e).caused_by(e))?;
    let base_model = elements(base_document.root_element())
        .find(|n| is(n, "model"))
        .ok_or_else(|| damaged(uri, "no model in it"))?;
    if includes(base_model) {
        return Err(damaged(
            uri,
            "includes another model in turn: a file includes one model of its own",
        ));
    }
    let (name, own) = (model.attribute("name"), base_model.attribute("name"));
    if name != own {
        return Err(damaged(
            "model",
            format!(
                "is named {:?} but includes {:?}: give it the same name",
                name.unwrap_or_default(),
                own.unwrap_or_default()
            ),
        ));
    }
    let mut merge = Merge {
        text: &included,
        edits: BTreeMap::new(),
        changes: Vec::new(),
    };
    for param in params.into_iter().flat_map(elements) {
        merge.param(base_model, param)?;
    }
    let mut merged = merge.written();
    // The values written into the model may use a prefix that it lacks.
    let sim = base_document
        .root_element()
        .lookup_namespace_uri(Some("sim"));
    if sim.is_none() && merged.contains("<sim:") {
        let at = base_document.root_element().range().start + "<sdf".len();
        merged.insert_str(at, &format!(" xmlns:sim=\"{SIM}\""));
    }
    Ok(Resolved {
        text: merged,
        base: Some(base),
        changes: merge.changes,
    })
}

/// The model a unit's file names: a built-in one as `model://NAME`, from
/// wherever the file is kept, else a file beside or above it.
fn fetch(uri: &str, file: Option<&Path>) -> Result<(String, Base), Error> {
    let at = "model/include/uri";
    if let Some(name) = uri.strip_prefix("model://") {
        let found = BUILT_INS.iter().find(|(id, _)| key(id) == key(name));
        let Some((id, text)) = found else {
            let ids = built_in_ids().join(", ");
            return Err(damaged(at, format!("{name}: not a built-in model ({ids})")));
        };
        let entry = sweepersim_robot_catalog::ROBOTS
            .iter()
            .find(|r| r.name == *id)
            .expect("the built-in models are the catalog's");
        return Ok(((*text).into(), Base::BuiltIn(entry.dir)));
    }
    let mut parts = Path::new(uri).components().rev();
    let name_fits = matches!(parts.next(), Some(Component::Normal(name))
        if Path::new(name).extension().is_some_and(|e| e == "sdf"));
    if uri.contains(':') || !name_fits || !parts.all(|p| p == Component::ParentDir) {
        return Err(damaged(
            at,
            format!("{uri}: expected model://NAME, or a .sdf file beside or above this one"),
        ));
    }
    let Some(file) = file else {
        return Err(damaged(
            at,
            format!("{uri}: found only beside a description file"),
        ));
    };
    let target = file.parent().unwrap_or(Path::new("")).join(uri);
    let same = |a: &Path, b: &Path| matches!((a.canonicalize(), b.canonicalize()), (Ok(a), Ok(b)) if a == b);
    if same(&target, file) {
        return Err(damaged(at, format!("{uri}: the file includes itself")));
    }
    let text =
        std::fs::read_to_string(&target).map_err(|e| Error::io(format!("{at}: {uri}: {e}"), e))?;
    let folder = target.parent().unwrap_or(Path::new("")).to_path_buf();
    Ok((text, Base::Folder(folder)))
}

/// What happens to one element of the included model.
struct Edit {
    range: Range<usize>,
    value: Option<String>,
    /// The new elements, each with its tag and name.
    added: Vec<(String, String)>,
}

struct Merge<'t> {
    text: &'t str,
    /// By where the element starts.
    edits: BTreeMap<usize, Edit>,
    changes: Vec<Change>,
}

impl Merge<'_> {
    fn edit(&mut self, target: Node) -> &mut Edit {
        let range = target.range();
        self.edits.entry(range.start).or_insert(Edit {
            range,
            value: None,
            added: Vec::new(),
        })
    }

    /// One element of `experimental:params`.
    fn param(&mut self, model: Node, param: Node) -> Result<(), Error> {
        let at = format!("model/include/experimental:params/{}", label(param));
        let Some(id) = param.attribute("element_id") else {
            return Err(damaged(&at, "needs an element_id"));
        };
        let shown = format!("{} {id}", param.tag_name().name());
        let at = format!("model/include/experimental:params/{shown}");
        match param.attribute("action") {
            Some("modify") => {
                for a in param.attributes() {
                    if !["element_id", "action"].contains(&a.name()) {
                        return Err(damaged(&at, format!("unknown attribute {}", a.name())));
                    }
                }
                let target = find(model, id, Some(param), &at)?;
                self.modify(target, param, &shown, 0)
            }
            // The element_id names the parent of a new element.
            Some("add") => {
                if param.attribute("name").is_none() {
                    return Err(damaged(&at, "a new element needs a name"));
                }
                let parent = if id.is_empty() {
                    model
                } else {
                    find(model, id, None, &at)?
                };
                self.add(parent, param, &at, &shown)
            }
            other => Err(damaged(
                &at,
                format!(
                    "action {:?}: only modify and add are read",
                    other.unwrap_or_default()
                ),
            )),
        }
    }

    fn modify(&mut self, target: Node, param: Node, path: &str, depth: usize) -> Result<(), Error> {
        for child in elements(param) {
            let path = format!("{path}/{}", label(child));
            if depth > DEEPEST {
                return Err(damaged(&path, "nested too deep"));
            }
            match child.attribute("action") {
                // As SDFormat has it, on a direct child and no deeper.
                Some("add") if depth == 0 => {
                    self.add(target, child, &path, &path)?;
                    continue;
                }
                None => {}
                Some(other) => {
                    return Err(damaged(
                        &path,
                        format!("action {other:?}: only add, and on a direct child"),
                    ))
                }
            }
            let mut found = elements(target).filter(|t| {
                t.tag_name() == child.tag_name()
                    && child
                        .attribute("name")
                        .map_or(true, |name| t.attribute("name") == Some(name))
            });
            let Some(found_one) = found.next() else {
                return Err(damaged(&path, "the model has no such element to modify"));
            };
            if found.next().is_some() {
                return Err(damaged(
                    &path,
                    "the model has several of these: it cannot be told which is meant",
                ));
            }
            let nested = elements(child).next().is_some();
            for a in child.attributes() {
                let note = a.namespace() == Some(SIM) && NOTES.contains(&a.name());
                let own = a.namespace().is_none() && a.name() == "name";
                if !(own || note && !nested) {
                    return Err(damaged(&path, format!("unknown attribute {}", a.name())));
                }
            }
            if nested {
                self.modify(found_one, child, &path, depth + 1)?;
                continue;
            }
            if elements(found_one).next().is_some() {
                return Err(damaged(&path, "holds elements: modify those"));
            }
            let to = child.text().unwrap_or_default().trim().to_string();
            let edit = self.edit(found_one);
            if edit.value.replace(escaped(&to)).is_some() || !edit.added.is_empty() {
                return Err(damaged(&path, "changed twice"));
            }
            let from = found_one.text().unwrap_or_default().trim().to_string();
            self.changes.push(Change {
                path,
                from: Some(from),
                to,
            });
        }
        Ok(())
    }

    fn add(&mut self, parent: Node, new: Node, at: &str, path: &str) -> Result<(), Error> {
        let mut xml = String::new();
        write(new, &mut xml, at, 0)?;
        let tag = label(new);
        let already = elements(parent).any(|t| {
            t.tag_name() == new.tag_name()
                && new
                    .attribute("name")
                    .map_or(true, |name| t.attribute("name") == Some(name))
        });
        let edit = self.edit(parent);
        if already || edit.added.iter().any(|(other, _)| *other == tag) {
            return Err(damaged(at, "the model has one already: modify it"));
        }
        if edit.value.is_some() {
            return Err(damaged(at, "changed twice"));
        }
        edit.added.push((tag, xml));
        let to = if elements(new).next().is_some() {
            "a new element".into()
        } else {
            new.text().unwrap_or_default().trim().to_string()
        };
        self.changes.push(Change {
            path: path.into(),
            from: None,
            to,
        });
        Ok(())
    }

    /// The included text with the edits made, the last first so that the
    /// places before it stay.
    fn written(&mut self) -> String {
        let mut text = self.text.to_string();
        for edit in std::mem::take(&mut self.edits).into_values().rev() {
            let Range { start, end } = edit.range;
            let old = &self.text[start..end];
            let adds = edit.value.is_none();
            let new = edit
                .value
                .unwrap_or_else(|| edit.added.into_iter().map(|(_, xml)| xml).collect());
            if old.ends_with("/>") {
                let tag = old[1..]
                    .split(|c: char| c.is_whitespace() || c == '/')
                    .next()
                    .unwrap_or_default();
                text.replace_range(end - 2..end, &format!(">{new}</{tag}>"));
            } else {
                let close = start + old.rfind("</").unwrap_or(old.len());
                let open = if adds { close } else { start + start_tag(old) };
                text.replace_range(open..close, &new);
            }
        }
        text
    }
}

/// The length of the start tag that `element` begins with.
fn start_tag(element: &str) -> usize {
    let mut quote = None;
    for (at, c) in element.char_indices() {
        match (quote, c) {
            (None, '>') => return at + 1,
            (None, '"' | '\'') => quote = Some(c),
            (Some(open), _) if open == c => quote = None,
            _ => {}
        }
    }
    element.len()
}

/// The element that `id` names, the names of links, joints, sensors and the
/// like joined by `::`. With `tag`, the last must be of the same kind.
fn find<'a, 'input>(
    model: Node<'a, 'input>,
    id: &str,
    tag: Option<Node>,
    at: &str,
) -> Result<Node<'a, 'input>, Error> {
    let mut here = model;
    let mut names = id.split("::").peekable();
    while let Some(name) = names.next() {
        let last = names.peek().is_none();
        let mut found = elements(here).filter(|n| {
            n.attribute("name") == Some(name)
                && tag.map_or(true, |tag| !last || n.tag_name() == tag.tag_name())
        });
        here = found
            .next()
            .ok_or_else(|| damaged(at, format!("the model has no {name:?} there")))?;
        if found.next().is_some() {
            return Err(damaged(at, format!("the model has several {name:?} there")));
        }
    }
    Ok(here)
}

fn escaped(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

/// A new element as XML, without what only says where it goes.
fn write(node: Node, out: &mut String, at: &str, depth: usize) -> Result<(), Error> {
    if depth > DEEPEST {
        return Err(damaged(at, "nested too deep"));
    }
    let prefix = match node.tag_name().namespace() {
        None => "",
        Some(SIM) => "sim:",
        Some(_) => return Err(damaged(at, "an element of another namespace")),
    };
    let tag = format!("{prefix}{}", node.tag_name().name());
    out.push('<');
    out.push_str(&tag);
    for a in node.attributes() {
        if a.namespace().is_none() && !["element_id", "action"].contains(&a.name()) {
            let value = escaped(a.value()).replace('"', "&quot;");
            out.push_str(&format!(" {}=\"{value}\"", a.name()));
        }
    }
    out.push('>');
    for child in node.children() {
        if child.is_element() {
            write(child, out, at, depth + 1)?;
        } else if child.is_text() {
            out.push_str(&escaped(child.text().unwrap_or_default()));
        }
    }
    out.push_str(&format!("</{tag}>"));
    Ok(())
}

#[cfg(test)]
mod tests;
