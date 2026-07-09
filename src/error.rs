//! Crate error and result types.

use std::fmt;

/// The error type for all fallible `pointcloud-rs` operations.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// An underlying I/O operation failed.
    Io(std::io::Error),
    /// The file could not be parsed: bad magic bytes, corrupt header,
    /// truncated data, and similar.
    Parse(String),
    /// The file format, format variant, or extension is not supported.
    UnsupportedFormat(String),
    /// The data violates an invariant, for example mismatched column lengths.
    InvalidData(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io(e) => write!(f, "I/O error: {e}"),
            Error::Parse(msg) => write!(f, "parse error: {msg}"),
            Error::UnsupportedFormat(msg) => write!(f, "unsupported format: {msg}"),
            Error::InvalidData(msg) => write!(f, "invalid data: {msg}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Io(e) => Some(e),
            _ => None,
        }
    }
}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

/// Convenience alias for `std::result::Result<T, pointcloud_rs::Error>`.
pub type Result<T> = std::result::Result<T, Error>;
