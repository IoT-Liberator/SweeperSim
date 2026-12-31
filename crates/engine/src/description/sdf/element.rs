// SPDX-License-Identifier: Apache-2.0
//! Walking a description's XML: every error names the element by its path
//! from the model, such as `joint drive_left/axis/limit/effort`.
use super::*;
use sweepersim_error::Error;

#[derive(Clone)]
pub(super) struct Element<'a, 'input> {
    pub(super) node: Node<'a, 'input>,
    pub(super) path: String,
}

impl<'a, 'input> Element<'a, 'input> {
    pub(super) fn root(node: Node<'a, 'input>) -> Self {
        Self {
            node,
            path: String::new(),
        }
    }

    pub(super) fn tag(&self) -> &'a str {
        self.node.tag_name().name()
    }

    pub(super) fn name(&self) -> &'a str {
        self.node.attribute("name").unwrap_or_default()
    }

    pub(super) fn at(&self, node: Node<'a, 'input>, label: &str) -> Self {
        let path = if self.path.is_empty() {
            label.to_string()
        } else {
            format!("{}/{label}", self.path)
        };
        Self { node, path }
    }

    pub(super) fn elements(&self) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(|n| n.is_element())
            .map(|n| self.at(n, n.tag_name().name()))
    }

    /// Children in the SDF namespace with this tag.
    pub(super) fn all(&self, tag: &'static str) -> impl Iterator<Item = Element<'a, 'input>> + '_ {
        self.node
            .children()
            .filter(move |n| {
                n.is_element() && n.tag_name().namespace().is_none() && n.tag_name().name() == tag
            })
            .map(move |n| {
                self.at(
                    n,
                    &format!("{tag} {}", n.attribute("name").unwrap_or_default()),
                )
            })
    }

    pub(super) fn named(&self, tag: &'static str, name: &str) -> Result<Self, Error> {
        self.all(tag).find(|e| e.name() == name).ok_or_else(|| {
            Error::damaged(format!(
                "{}: missing",
                self.at(self.node, &format!("{tag} {name}")).path
            ))
        })
    }

    /// Follow a `/`-separated path of unnamed SDF children.
    pub(super) fn child(&self, path: &str) -> Result<Self, Error> {
        let mut here = self.clone();
        for tag in path.split('/') {
            let next = here.node.children().find(|n| {
                n.is_element() && n.tag_name().namespace().is_none() && n.tag_name().name() == tag
            });
            here = match next {
                Some(node) => here.at(node, tag),
                None => {
                    return Err(Error::damaged(format!(
                        "{}: missing",
                        here.at(here.node, tag).path
                    )))
                }
            };
        }
        Ok(here)
    }

    /// A child in the simulator's own namespace.
    pub(super) fn sim(&self, tag: &str) -> Result<Self, Error> {
        let label = format!("sim:{tag}");
        self.node
            .children()
            .find(|n| {
                n.is_element()
                    && n.tag_name().namespace() == Some(SIM)
                    && n.tag_name().name() == tag
            })
            .map(|n| self.at(n, &label))
            .ok_or_else(|| Error::damaged(format!("{}: missing", self.at(self.node, &label).path)))
    }

    pub(super) fn noise_seed(&self) -> Result<u64, Error> {
        let text = self.node.text().unwrap_or_default().trim();
        match text.strip_prefix("0x") {
            Some(hex) => u64::from_str_radix(hex, 16),
            None => text.parse(),
        }
        .map_err(|_| {
            Error::damaged(format!(
                "{}: expected a whole number or 0x and hex digits",
                self.path
            ))
        })
    }

    pub(super) fn number(&self) -> Result<f64, Error> {
        self.node
            .text()
            .and_then(|t| t.trim().parse().ok())
            .filter(|n: &f64| n.is_finite())
            .ok_or_else(|| Error::damaged(format!("{}: expected a number", self.path)))
    }

    pub(super) fn num(&self, path: &str) -> Result<f64, Error> {
        self.child(path)?.number()
    }

    /// `true` or `false`.
    pub(super) fn boolean(&self) -> Result<bool, Error> {
        match self.node.text().map(str::trim) {
            Some("true") => Ok(true),
            Some("false") => Ok(false),
            _ => Err(Error::damaged(format!(
                "{}: expected true or false",
                self.path
            ))),
        }
    }

    pub(super) fn sim_num(&self, tag: &str) -> Result<f64, Error> {
        self.sim(tag)?.number()
    }

    /// A number that may be absent, but must be well formed when present.
    pub(super) fn optional(&self, path: &str) -> Result<Option<f64>, Error> {
        match self.child(path) {
            Ok(element) => element.number().map(Some),
            Err(_) => Ok(None),
        }
    }

    /// The numbers, however many, separated by white space.
    pub(super) fn list(&self) -> Result<Vec<f64>, Error> {
        let text = self.node.text().unwrap_or_default();
        text.split_ascii_whitespace()
            .map(|w| w.parse().ok().filter(|n: &f64| n.is_finite()))
            .collect::<Option<_>>()
            .ok_or_else(|| Error::damaged(format!("{}: expected numbers", self.path)))
    }

    /// Exactly `N` numbers separated by white space.
    pub(super) fn numbers<const N: usize>(&self) -> Result<[f64; N], Error> {
        let mut values = [0.0; N];
        let mut words = self
            .node
            .text()
            .unwrap_or_default()
            .split_ascii_whitespace();
        for value in &mut values {
            *value = words
                .next()
                .and_then(|w| w.parse().ok())
                .filter(|n: &f64| n.is_finite())
                .ok_or_else(|| Error::damaged(format!("{}: expected {N} numbers", self.path)))?;
        }
        match words.next() {
            Some(_) => Err(Error::damaged(format!(
                "{}: expected {N} numbers",
                self.path
            ))),
            None => Ok(values),
        }
    }

    /// `<pose>x y z roll pitch yaw</pose>`, or the origin when absent. Only
    /// the default frames are read: a link's pose in the model frame, a
    /// joint's in its child link's, anything else's in its link's. A pose
    /// in another frame, or in degrees, is refused.
    pub(super) fn pose(&self) -> Result<[f64; 6], Error> {
        let Ok(pose) = self.child("pose") else {
            return Ok([0.0; 6]);
        };
        if let Some(frame) = pose.node.attribute("relative_to").filter(|f| !f.is_empty()) {
            return Err(Error::damaged(format!(
                "{}: relative_to {frame:?} is not supported",
                pose.path
            )));
        }
        if pose
            .node
            .attribute("degrees")
            .is_some_and(|d| d.trim() == "true")
        {
            return Err(Error::damaged(format!(
                "{}: degrees are not supported",
                pose.path
            )));
        }
        let mut values = [0.0; 6];
        let mut words = pose
            .node
            .text()
            .unwrap_or_default()
            .split_ascii_whitespace();
        for value in &mut values {
            *value = words
                .next()
                .and_then(|w| w.parse().ok())
                .filter(|n: &f64| n.is_finite())
                .ok_or_else(|| Error::damaged(format!("{}: expected six numbers", pose.path)))?;
        }
        match words.next() {
            Some(_) => Err(Error::damaged(format!(
                "{}: expected six numbers",
                pose.path
            ))),
            None => Ok(values),
        }
    }
}

/// `sim:profile`, `sim:board` or `sim:processors`, read strictly: given at
/// most once, with no attribute or child element it does not define, so that
/// a misspelling is an error and not something left out.
pub(super) fn declaration<'a, 'input>(
    model: &Element<'a, 'input>,
    tag: &str,
    attributes: &[&str],
    child: Option<(&str, &[&str])>,
) -> Result<Option<Element<'a, 'input>>, Error> {
    fn check(
        e: &Element,
        attributes: &[&str],
        child: Option<(&str, &[&str])>,
    ) -> Result<(), Error> {
        if let Some(a) = e
            .node
            .attributes()
            .iter()
            .find(|a| !attributes.contains(&a.name()))
        {
            return Err(Error::damaged(format!(
                "{}: unknown attribute {}",
                e.path,
                a.name()
            )));
        }
        for item in e.elements() {
            match child {
                Some((name, allowed))
                    if item.tag() == name && item.node.tag_name().namespace() == Some(SIM) =>
                {
                    check(&item, allowed, None)?;
                }
                _ => {
                    return Err(Error::damaged(format!(
                        "{}: unknown element {}",
                        e.path,
                        item.tag()
                    )))
                }
            }
        }
        Ok(())
    }
    let mut found = model
        .node
        .children()
        .filter(|n| n.tag_name().namespace() == Some(SIM) && n.tag_name().name() == tag)
        .map(|n| model.at(n, &format!("sim:{tag}")));
    let Some(first) = found.next() else {
        return Ok(None);
    };
    if found.next().is_some() {
        return Err(Error::damaged(format!("{}: given twice", first.path)));
    }
    check(&first, attributes, child)?;
    Ok(Some(first))
}
