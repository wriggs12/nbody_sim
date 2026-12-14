//! File formats for simulation output: position snapshots (binary or CSV) and
//! diagnostics logs (CSV). Everything works on generic `Read`/`Write`.

pub mod diagnostics_log;
pub mod snapshot;

pub use diagnostics_log::DiagnosticsLog;
pub use snapshot::{
    BinarySnapshotWriter, CsvSnapshotWriter, Frame, FrameSink, SnapshotFormat, SnapshotReader,
};
