// SPDX-License-Identifier: Apache-2.0
use std::{fmt, num::NonZeroU64};

/// Opaque, non-reused handle within one host lifetime. Transports add a host
/// namespace and validate it before resolving a handle in a registry.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct SessionId(NonZeroU64);

impl SessionId {
    /// Construct from a host-assigned serial. Zero is reserved.
    pub fn from_serial(serial: u64) -> Option<Self> {
        NonZeroU64::new(serial).map(Self)
    }

    /// Host-local serial for adapters.
    pub fn serial(self) -> u64 {
        self.0.get()
    }
}

/// Process-local registry assignment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SessionRole {
    Application,
    Independent,
}

/// A timeline revision. At creation this is zero; reset increments it.
/// Guest-initiated resets are events within the current generation.
#[derive(Clone, Copy, Debug, Default, Eq, Hash, PartialEq)]
pub struct Generation(pub u64);

/// Identity passed with every operation that targets an existing timeline.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct SessionKey {
    pub id: SessionId,
    pub generation: Generation,
}

/// Lifecycle at the latest published state boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SessionState {
    Created,
    Running,
    Paused,
    Stopped,
    Failed,
}

/// Failure of a contract operation. Simulated faults can instead be reported
/// as typed stop reasons with a usable paused state.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SessionError {
    Unsupported {
        operation: &'static str,
        detail: String,
    },
    InvalidState {
        state: Option<SessionState>,
        detail: String,
    },
    InvalidArgument {
        detail: String,
    },
    /// A set of processors the robot may not run with; `code` does not
    /// change, `detail` is the sentence to show.
    Refused {
        code: &'static str,
        detail: String,
    },
    /// A library or a worker does not come back from a call; `detail` says
    /// which and for how long.
    NotAnswering {
        detail: String,
    },
    BackendFailure {
        backend: String,
        detail: String,
    },
}

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unsupported { operation, detail } => {
                write!(f, "{operation} unsupported: {detail}")
            }
            Self::InvalidState { state, detail } => write!(f, "invalid state {state:?}: {detail}"),
            Self::InvalidArgument { detail } => write!(f, "invalid argument: {detail}"),
            Self::Refused { code, detail } => write!(f, "{detail} [{code}]"),
            Self::NotAnswering { detail } => f.write_str(detail),
            Self::BackendFailure { backend, detail } => write!(f, "{backend}: {detail}"),
        }
    }
}

impl std::error::Error for SessionError {}

/// Result common to synchronous requests and admission of queued work.
pub type SessionResult<T> = Result<T, SessionError>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_is_reserved_and_serials_round_trip() {
        assert_eq!(SessionId::from_serial(0), None);
        assert_eq!(SessionId::from_serial(u64::MAX).unwrap().serial(), u64::MAX);
    }

    #[test]
    fn reset_keeps_session_identity_and_changes_timeline_identity() {
        let id = SessionId::from_serial(1).unwrap();
        let initial = SessionKey {
            id,
            generation: Generation(0),
        };
        let reset = SessionKey {
            id,
            generation: Generation(1),
        };
        assert_eq!(initial.id, reset.id);
        assert_ne!(initial, reset);
    }
}
