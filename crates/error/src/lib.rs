// SPDX-License-Identifier: MIT OR Apache-2.0
//! Why something could not be done: a sentence for people, a [`Kind`] that says
//! what a caller can do about it, and the error that caused it where there is one.

use std::{error::Error as Cause, fmt, io};

/// What a caller can do differently.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A file that is needed is not there.
    Missing,
    /// A file or what it holds cannot be read as what it should be.
    Damaged,
    /// Made by a newer program than this one.
    Newer,
    /// The user's settings or input do not allow it: change them.
    Refused,
    /// This computer cannot do it.
    Unsupported,
    /// The process that was doing it is gone.
    Gone,
    /// A fault in the engine or in the firmware it runs.
    Fault,
}

/// Shown to people as its sentence alone. Two are equal when they are of one
/// kind and say the same.
#[derive(Debug)]
pub struct Error {
    kind: Kind,
    sentence: String,
    source: Option<Box<dyn Cause + Send + Sync>>,
}

pub type Result<T, E = Error> = std::result::Result<T, E>;

macro_rules! kinds {
    ($($name:ident $kind:ident),*) => {$(
        #[doc = concat!("An error of [`Kind::", stringify!($kind), "`].")]
        pub fn $name(sentence: impl Into<String>) -> Self {
            Self::new(Kind::$kind, sentence)
        }
    )*};
}

impl Error {
    pub fn new(kind: Kind, sentence: impl Into<String>) -> Self {
        Self {
            kind,
            sentence: sentence.into(),
            source: None,
        }
    }

    kinds!(missing Missing, damaged Damaged, newer Newer, refused Refused, unsupported Unsupported, gone Gone, fault Fault);

    /// What the system said when a file was asked for.
    pub fn io(sentence: impl Into<String>, source: io::Error) -> Self {
        let kind = if source.kind() == io::ErrorKind::NotFound {
            Kind::Missing
        } else {
            Kind::Fault
        };
        Self::new(kind, sentence).caused_by(source)
    }

    pub fn kind(&self) -> Kind {
        self.kind
    }

    /// With the error that caused it.
    pub fn caused_by(mut self, source: impl Cause + Send + Sync + 'static) -> Self {
        self.source = Some(Box::new(source));
        self
    }
}

impl PartialEq for Error {
    fn eq(&self, other: &Self) -> bool {
        self.kind == other.kind && self.sentence == other.sentence
    }
}

impl Eq for Error {}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.sentence)
    }
}

impl Cause for Error {
    fn source(&self) -> Option<&(dyn Cause + 'static)> {
        self.source.as_deref().map(|source| source as _)
    }
}

/// Says what was being done: the sentence becomes `what: sentence`.
pub trait Context<T> {
    /// Keeps the kind of an [`Error`]. A file that is not found is
    /// [`Kind::Missing`], another failure of the system [`Kind::Fault`], and
    /// any other error, which comes from reading something, [`Kind::Damaged`].
    fn context(self, what: impl fmt::Display) -> Result<T>;
}

impl<T, E: Cause + Send + Sync + 'static> Context<T> for std::result::Result<T, E> {
    fn context(self, what: impl fmt::Display) -> Result<T> {
        self.map_err(|e| {
            let any: &(dyn Cause + 'static) = &e;
            let kind = if let Some(ours) = any.downcast_ref::<Error>() {
                ours.kind
            } else if let Some(system) = any.downcast_ref::<io::Error>() {
                if system.kind() == io::ErrorKind::NotFound {
                    Kind::Missing
                } else {
                    Kind::Fault
                }
            } else {
                Kind::Damaged
            };
            Error::new(kind, format!("{what}: {e}")).caused_by(e)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn context_adds_to_the_sentence_and_keeps_the_kind_and_the_cause() {
        let inner: Result<()> = Err(Error::newer("too new"));
        let error = inner.context("house.json").unwrap_err();
        assert_eq!(error.to_string(), "house.json: too new");
        assert_eq!(error.kind(), Kind::Newer);
        assert_eq!(
            error.source().map(ToString::to_string).as_deref(),
            Some("too new")
        );
    }

    #[test]
    fn a_file_that_is_not_there_is_missing() {
        let read: io::Result<()> = Err(io::ErrorKind::NotFound.into());
        assert_eq!(read.context("x").unwrap_err().kind(), Kind::Missing);
        let number = "x".parse::<u32>().context("seed").unwrap_err();
        assert_eq!(number.kind(), Kind::Damaged);
    }
}
