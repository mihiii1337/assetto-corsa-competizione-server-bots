//! Stream measured tyre contacts from one or more gzip members.
use super::Area;
use flate2::read::MultiGzDecoder;
use std::io::{self, BufRead, BufReader, Read};

const HEADER: &str = "t,id,u,lat,left,right,corner,x,y,z,load,category,course,pit";
const MAX_LINE: usize = 2048;

pub(super) fn contacts(
    path: &std::path::Path,
    area: Area,
    mut emit: impl FnMut([f64; 3]),
) -> io::Result<()> {
    read_contacts(std::fs::File::open(path)?, area, &mut emit)
}

fn read_contacts(input: impl Read, area: Area, emit: &mut impl FnMut([f64; 3])) -> io::Result<()> {
    let mut csv = BufReader::new(MultiGzDecoder::new(input));
    let mut line = String::new();
    let mut found = false;
    for number in 1_u64.. {
        line.clear();
        let size = csv
            .by_ref()
            .take(MAX_LINE as u64 + 1)
            .read_line(&mut line)?;
        if size == 0 && number > 1 {
            break;
        }
        let invalid = || {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("Invalid contact line {number}"),
            )
        };
        if size > MAX_LINE {
            return Err(invalid());
        }
        let row = line
            .strip_suffix("\r\n")
            .or_else(|| line.strip_suffix('\n'))
            .unwrap_or(&line);
        if number == 1 {
            if row != HEADER {
                return Err(invalid());
            }
            continue;
        }
        let mut fields = row.split(',');
        let [t, id, u, lat, left, right, corner, x, y, z, load, category, course, lane] =
            std::array::from_fn(|_| fields.next().unwrap_or_default());
        let integer = |s: &str| s.parse::<u32>().map_err(|_| invalid());
        let finite = |s: &str| {
            s.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(invalid)
        };
        integer(id)?;
        for field in [t, u, lat, left, right] {
            finite(field)?;
        }
        let point = [finite(x)?, finite(y)?, finite(z)?];
        let load = finite(load)?;
        let (category, course, lane) = (integer(category)?, integer(course)?, integer(lane)?);
        if fields.next().is_some()
            || point.iter().any(|v| v.abs() >= 100_000.)
            || integer(corner)? > 3
            || course > 1
            || lane > 1
        {
            return Err(invalid());
        }
        if load > 0. && load < 100_000. && category == 1 && (course, lane) == area.flags() {
            emit(point);
            found = true;
        }
    }
    if !found {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "No matching tyre contacts",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::{write::GzEncoder, Compression};
    use std::io::Write;

    const ROAD: &str = "0,4,1.2,0,3,4,3,-1,2,3,450,1,1,0";
    const PIT: &str = "1,2,-0.1,0,3,4,0,4,5,6,550,1,1,1";

    fn gzip(text: &str) -> Vec<u8> {
        let mut writer = GzEncoder::new(Vec::new(), Compression::fast());
        writer.write_all(text.as_bytes()).unwrap();
        writer.finish().unwrap()
    }

    #[test]
    fn select_loaded_contacts_across_members() {
        let mut input = gzip(&format!("{HEADER}\r\n{ROAD}\r\n"));
        for tail in ["0,1,1,0", "100000,1,1,0", "450,2,1,0", "450,1,0,0"] {
            input.extend(gzip(&format!("{}\n", ROAD.replace("450,1,1,0", tail))));
        }
        input.extend(gzip(PIT));
        for (area, expected) in [
            (Area::Road, [-1., 2., 3.]),
            (Area::Pit, [4., 5., 6.]),
            (Area::Outside, [-1., 2., 3.]),
        ] {
            let mut points = Vec::new();
            read_contacts(input.as_slice(), area, &mut |p| points.push(p)).unwrap();
            assert_eq!(points, [expected]);
        }
    }

    #[test]
    fn reject_bad_or_empty_input() {
        for row in [
            ROAD.replace("0,4,", "0,-1,"),
            ROAD.replace("1.2", "NaN"),
            ROAD.replace("3,-1,", "4,-1,"),
            ROAD.replace("-1,", "-100000,"),
            PIT.replace("550", "inf"),
            format!("{ROAD},"),
            "0,1".into(),
            "0".repeat(MAX_LINE + 1),
        ] {
            let input = gzip(&format!("{HEADER}\n{ROAD}\n{row}"));
            assert!(read_contacts(input.as_slice(), Area::Road, &mut |_| {}).is_err());
        }
        for text in [format!("wrong\n{ROAD}"), format!("{HEADER}\n{PIT}")] {
            assert!(read_contacts(gzip(&text).as_slice(), Area::Road, &mut |_| {}).is_err());
        }
    }
}
