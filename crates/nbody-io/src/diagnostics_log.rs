//! CSV log of conserved quantities over time.

use std::io::{self, Write};

use nbody_core::Diagnostics;

pub const HEADER: &str = "step,time,kinetic,potential,total,rel_energy_error,px,py,pz,lx,ly,lz";

pub struct DiagnosticsLog<W: Write> {
    out: W,
}

impl<W: Write> DiagnosticsLog<W> {
    pub fn new(mut out: W) -> io::Result<Self> {
        writeln!(out, "{HEADER}")?;
        Ok(Self { out })
    }

    pub fn write(
        &mut self,
        step: u64,
        time: f64,
        d: &Diagnostics,
        rel_energy_error: f64,
    ) -> io::Result<()> {
        let (p, l) = (d.momentum, d.angular_momentum);
        writeln!(
            self.out,
            "{step},{time},{},{},{},{rel_energy_error:e},{:e},{:e},{:e},{:e},{:e},{:e}",
            d.kinetic,
            d.potential,
            d.total_energy(),
            p.x,
            p.y,
            p.z,
            l.x,
            l.y,
            l.z
        )
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.out.flush()
    }

    pub fn into_inner(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nbody_core::DVec3;

    #[test]
    fn writes_header_and_row() {
        let d = Diagnostics {
            kinetic: 1.0,
            potential: -2.0,
            momentum: DVec3::ZERO,
            angular_momentum: DVec3::Z,
        };
        let mut log = DiagnosticsLog::new(Vec::new()).unwrap();
        log.write(3, 0.5, &d, 1e-6).unwrap();
        let text = String::from_utf8(log.into_inner().unwrap()).unwrap();
        let mut lines = text.lines();
        assert_eq!(lines.next(), Some(HEADER));
        let row: Vec<&str> = lines.next().unwrap().split(',').collect();
        assert_eq!(row.len(), HEADER.split(',').count());
        assert_eq!(&row[..5], &["3", "0.5", "1", "-2", "-1"]);
        assert_eq!(row[5], "1e-6");
    }
}
