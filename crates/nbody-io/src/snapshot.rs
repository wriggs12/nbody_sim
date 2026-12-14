//! Position snapshots.
//!
//! # Binary format (version 1, little-endian)
//!
//! ```text
//! header:  magic   [u8; 8] = b"NBODYSNP"
//!          version u32     = 1
//!          n       u64     number of bodies
//!          masses  n × f64
//! frames:  step    u64
//!          time    f64
//!          pos     n × [f32; 3]
//! ```
//!
//! Frames have a fixed size, so the frame count follows from the file length.
//! Positions are stored as `f32`, which is plenty for plotting and replay but
//! not for restarting a simulation.
//!
//! # CSV format
//!
//! One row per body per frame: `step,time,id,x,y,z`.

use std::io::{self, Read, Write};

use nbody_core::DVec3;

pub const MAGIC: &[u8; 8] = b"NBODYSNP";
pub const VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapshotFormat {
    Binary,
    Csv,
}

impl SnapshotFormat {
    /// `.csv` means CSV; anything else is binary.
    pub fn from_path(path: &std::path::Path) -> Self {
        match path.extension().and_then(|e| e.to_str()) {
            Some(ext) if ext.eq_ignore_ascii_case("csv") => Self::Csv,
            _ => Self::Binary,
        }
    }
}

/// Something that accepts one frame of positions at a time.
pub trait FrameSink {
    fn write_frame(&mut self, step: u64, time: f64, positions: &[DVec3]) -> io::Result<()>;
    fn flush(&mut self) -> io::Result<()>;
}

fn check_len(expected: usize, got: usize) -> io::Result<()> {
    if expected == got {
        Ok(())
    } else {
        Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            format!("frame has {got} bodies, file was created for {expected}"),
        ))
    }
}

pub struct BinarySnapshotWriter<W: Write> {
    out: W,
    n: usize,
    buf: Vec<u8>,
}

impl<W: Write> BinarySnapshotWriter<W> {
    /// Write the header. The body count is fixed by `masses.len()`.
    pub fn new(mut out: W, masses: &[f64]) -> io::Result<Self> {
        out.write_all(MAGIC)?;
        out.write_all(&VERSION.to_le_bytes())?;
        out.write_all(&(masses.len() as u64).to_le_bytes())?;
        for m in masses {
            out.write_all(&m.to_le_bytes())?;
        }
        Ok(Self {
            out,
            n: masses.len(),
            buf: Vec::with_capacity(16 + 12 * masses.len()),
        })
    }

    pub fn into_inner(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

impl<W: Write> FrameSink for BinarySnapshotWriter<W> {
    fn write_frame(&mut self, step: u64, time: f64, positions: &[DVec3]) -> io::Result<()> {
        check_len(self.n, positions.len())?;
        self.buf.clear();
        self.buf.extend_from_slice(&step.to_le_bytes());
        self.buf.extend_from_slice(&time.to_le_bytes());
        for p in positions {
            for c in p.as_vec3().to_array() {
                self.buf.extend_from_slice(&c.to_le_bytes());
            }
        }
        self.out.write_all(&self.buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }
}

pub struct CsvSnapshotWriter<W: Write> {
    out: W,
    n: usize,
}

impl<W: Write> CsvSnapshotWriter<W> {
    pub fn new(mut out: W, n: usize) -> io::Result<Self> {
        writeln!(out, "step,time,id,x,y,z")?;
        Ok(Self { out, n })
    }
}

impl<W: Write> FrameSink for CsvSnapshotWriter<W> {
    fn write_frame(&mut self, step: u64, time: f64, positions: &[DVec3]) -> io::Result<()> {
        check_len(self.n, positions.len())?;
        for (id, p) in positions.iter().enumerate() {
            writeln!(self.out, "{step},{time},{id},{},{},{}", p.x, p.y, p.z)?;
        }
        Ok(())
    }

    fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }
}

/// One frame read back from a binary snapshot file.
#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub step: u64,
    pub time: f64,
    pub positions: Vec<[f32; 3]>,
}

pub struct SnapshotReader<R: Read> {
    input: R,
    masses: Vec<f64>,
    buf: Vec<u8>,
}

fn invalid(msg: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.into())
}

impl<R: Read> SnapshotReader<R> {
    /// Read and validate the header.
    pub fn new(mut input: R) -> io::Result<Self> {
        let mut magic = [0u8; 8];
        input.read_exact(&mut magic)?;
        if &magic != MAGIC {
            return Err(invalid("not an n-body snapshot file (bad magic)"));
        }
        let mut b4 = [0u8; 4];
        input.read_exact(&mut b4)?;
        let version = u32::from_le_bytes(b4);
        if version != VERSION {
            return Err(invalid(format!("unsupported snapshot version {version}")));
        }
        let mut b8 = [0u8; 8];
        input.read_exact(&mut b8)?;
        let n = usize::try_from(u64::from_le_bytes(b8))
            .map_err(|_| invalid("body count does not fit in memory"))?;

        let mut raw = vec![
            0u8;
            n.checked_mul(8)
                .ok_or_else(|| invalid("body count overflow"))?
        ];
        input.read_exact(&mut raw)?;
        let masses = raw
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect();

        Ok(Self {
            input,
            masses,
            buf: vec![0u8; 16 + 12 * n],
        })
    }

    pub fn masses(&self) -> &[f64] {
        &self.masses
    }

    pub fn body_count(&self) -> usize {
        self.masses.len()
    }

    /// The next frame, or `None` at a clean end of file. A truncated frame is
    /// an error.
    pub fn read_frame(&mut self) -> io::Result<Option<Frame>> {
        let mut filled = 0;
        while filled < self.buf.len() {
            match self.input.read(&mut self.buf[filled..]) {
                Ok(0) => break,
                Ok(k) => filled += k,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
        if filled == 0 {
            return Ok(None);
        }
        if filled < self.buf.len() {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "snapshot file ends in the middle of a frame",
            ));
        }

        let step = u64::from_le_bytes(self.buf[0..8].try_into().unwrap());
        let time = f64::from_le_bytes(self.buf[8..16].try_into().unwrap());
        let positions = self.buf[16..]
            .as_chunks::<4>()
            .0
            .as_chunks::<3>()
            .0
            .iter()
            .map(|xyz| xyz.map(f32::from_le_bytes))
            .collect();
        Ok(Some(Frame {
            step,
            time,
            positions,
        }))
    }
}

impl<R: Read> Iterator for SnapshotReader<R> {
    type Item = io::Result<Frame>;

    fn next(&mut self) -> Option<Self::Item> {
        self.read_frame().transpose()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_round_trip() {
        let masses = [1.0, 0.5, 0.25];
        let frames = [
            [DVec3::new(1.0, 2.0, 3.0), DVec3::ZERO, DVec3::splat(-1.5)],
            [DVec3::new(0.1, 0.2, 0.3), DVec3::X, DVec3::Y],
        ];
        let mut w = BinarySnapshotWriter::new(Vec::new(), &masses).unwrap();
        for (k, f) in frames.iter().enumerate() {
            w.write_frame(k as u64 * 10, k as f64 * 0.5, f).unwrap();
        }
        let bytes = w.into_inner().unwrap();
        assert_eq!(bytes.len(), 8 + 4 + 8 + 3 * 8 + 2 * (16 + 3 * 12));

        let mut r = SnapshotReader::new(bytes.as_slice()).unwrap();
        assert_eq!(r.masses(), &masses);
        let read: Vec<Frame> = r.by_ref().collect::<io::Result<_>>().unwrap();
        assert_eq!(read.len(), 2);
        assert_eq!(read[1].step, 10);
        assert_eq!(read[1].time, 0.5);
        for (frame, expected) in read.iter().zip(&frames) {
            for (p, e) in frame.positions.iter().zip(expected) {
                assert_eq!(*p, e.as_vec3().to_array());
            }
        }
    }

    #[test]
    fn truncated_frame_is_an_error() {
        let mut w = BinarySnapshotWriter::new(Vec::new(), &[1.0]).unwrap();
        w.write_frame(0, 0.0, &[DVec3::ZERO]).unwrap();
        let mut bytes = w.into_inner().unwrap();
        bytes.pop();
        let mut r = SnapshotReader::new(bytes.as_slice()).unwrap();
        assert_eq!(
            r.read_frame().unwrap_err().kind(),
            io::ErrorKind::UnexpectedEof
        );
    }

    #[test]
    fn wrong_body_count_is_rejected() {
        let mut w = BinarySnapshotWriter::new(Vec::new(), &[1.0, 1.0]).unwrap();
        assert!(w.write_frame(0, 0.0, &[DVec3::ZERO]).is_err());
    }

    #[test]
    fn bad_magic_is_rejected() {
        assert!(SnapshotReader::new(&b"NOTASNAPxxxxxxxxxxxxxxxx"[..]).is_err());
    }

    #[test]
    fn csv_rows() {
        let mut w = CsvSnapshotWriter::new(Vec::new(), 2).unwrap();
        w.write_frame(5, 0.25, &[DVec3::new(1.0, 2.0, 3.0), DVec3::ZERO])
            .unwrap();
        let text = String::from_utf8(w.out).unwrap();
        assert_eq!(text, "step,time,id,x,y,z\n5,0.25,0,1,2,3\n5,0.25,1,0,0,0\n");
    }

    #[test]
    fn format_from_extension() {
        use std::path::Path;
        assert_eq!(
            SnapshotFormat::from_path(Path::new("a.CSV")),
            SnapshotFormat::Csv
        );
        assert_eq!(
            SnapshotFormat::from_path(Path::new("a.bin")),
            SnapshotFormat::Binary
        );
        assert_eq!(
            SnapshotFormat::from_path(Path::new("a")),
            SnapshotFormat::Binary
        );
    }
}
