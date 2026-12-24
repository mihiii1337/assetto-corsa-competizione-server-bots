//! Restore a validated, locally captured circuit into a fresh world.
use super::*;
use flate2::read::GzDecoder;
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::{BufReader, Read},
    path::{Path, PathBuf},
};

#[derive(Deserialize)]
struct Identity {
    track: String,
    version: u8,
    build: String,
    line: String,
    install: PathBuf,
    packages: Vec<(String, u64, i64)>,
    checkpoints: Vec<String>,
}
#[derive(Deserialize)]
pub(crate) struct Cache {
    #[serde(skip)]
    embedded: bool,
    identity: Identity,
    scene: Scene,
    #[serde(default)]
    pub(crate) approaches: BTreeMap<u8, super::approach::Approaches>,
    #[serde(rename = "trafficSpacing")]
    pub(crate) traffic_spacing: Option<crate::TrafficPlan>,
    #[serde(default, rename = "alignGridControlTime")]
    pub(crate) align_grid_control_time: bool,
    #[serde(rename = "timingSamples")]
    pub(crate) timing_samples: Option<super::crossings::Measurements>,
    #[serde(rename = "markerSupplement")]
    pub(crate) marker_supplement: Option<super::crossings::Supplement>,
}
#[derive(Deserialize)]
struct Scene {
    lane: line::Reference,
    routes: BTreeMap<String, Route>,
    merge: BTreeMap<String, f32>,
    pit_grid: Grid,
    brakes: Vec<f32>,
    environment: Conditions,
    surfaces: Vec<surface::Surface>,
    models: BTreeMap<i32, Json>,
}
impl Cache {
    pub(crate) fn take_timing(
        &mut self,
    ) -> Result<(Option<[f64; 3]>, Option<super::crossings::Supplement>)> {
        let lines = self
            .timing_samples
            .take()
            .map(|samples| samples.lines())
            .transpose()?;
        let extra = self
            .marker_supplement
            .take()
            .map(|e| e.check(&self.identity.track, lines))
            .transpose()?;
        Ok((lines, extra))
    }
}

fn verify_packages(content: &Path, expected: &[(String, u64, i64)]) -> Result<()> {
    let mut installed = BTreeMap::new();
    for entry in fs::read_dir(content.join("Paks")).map_err(|_| INVALID)? {
        let e = entry.map_err(|_| INVALID)?;
        if !e
            .path()
            .extension()
            .is_some_and(|n| n.eq_ignore_ascii_case("pak"))
        {
            continue;
        }
        let meta = e.metadata().map_err(|_| INVALID)?;
        let time = meta
            .modified()
            .map_err(|_| INVALID)?
            .duration_since(std::time::UNIX_EPOCH)
            .map_err(|_| INVALID)?;
        let ns = i64::try_from(time.as_nanos()).map_err(|_| INVALID)?;
        installed.insert(
            e.file_name().into_string().map_err(|_| INVALID)?,
            (meta.len(), ns),
        );
    }
    if expected.is_empty()
        || installed.len() != expected.len()
        || !expected
            .iter()
            .all(|(name, len, time)| installed.remove(name) == Some((*len, *time)))
    {
        return Err(INVALID);
    }
    Ok(())
}
pub(crate) fn read(
    cache: &Path,
    circuit: Circuit,
    expected: Option<&[String; 4]>,
) -> Result<Cache> {
    let file = crate::reference_files::open(cache).map_err(|_| INVALID)?;
    let reader = BufReader::new(GzDecoder::new(file).take(512 * 1024 * 1024));
    let Cache {
        identity,
        scene,
        timing_samples,
        marker_supplement,
        approaches,
        traffic_spacing,
        align_grid_control_time,
        ..
    } = serde_json::from_reader(reader).map_err(|_| INVALID)?;
    if identity.version != 1
        || identity.track != circuit.name()
        || identity.checkpoints.len() != 4
        || expected.is_some_and(|hashes| identity.checkpoints.as_slice() != hashes)
        || identity.build != crate::installation::GAME_HASH
        || identity.line != scene.lane.hash
        || scene.surfaces.is_empty()
        || scene.models.is_empty()
        || !circuit.valid_brake_table(&scene.brakes)
    {
        return Err(INVALID);
    }
    for (&key, model) in &scene.models {
        if model["carId"].as_i64() != Some(key.into()) {
            return Err(INVALID);
        }
    }
    for &model in approaches.keys() {
        if !scene
            .models
            .values()
            .any(|m| m["carModel"].as_u64() == Some(model.into()))
        {
            return Err(INVALID);
        }
    }
    Ok(Cache {
        approaches,
        traffic_spacing,
        align_grid_control_time,
        identity,
        scene,
        timing_samples,
        marker_supplement,
        embedded: crate::reference_files::embedded(cache),
    })
}

#[cfg(test)]
impl Cache {
    pub(crate) fn models(&self) -> &BTreeMap<i32, Json> {
        &self.scene.models
    }
}

pub(crate) fn create_manager(builder: &mut WorldBuilder, engine: u64, track: u64) -> Result<u64> {
    let mut splines = [0; 3];
    for p in &mut splines {
        *p = builder.allocate(0xe8)?;
        builder
            .g
            .call_limited(builder.g.base + 0x346a480, &[*p], &[], &[], 10_000_000)?;
    }
    builder.g.call_limited(
        builder.g.base + 0x3476380,
        &[track, splines[0], splines[1], splines[2]],
        &[],
        &[],
        10_000_000,
    )?;
    let manager = builder.g.read::<u64>(track + 0x80)?;
    if manager == 0 || builder.g.read::<u64>(manager + 0x3b0)? != engine {
        return Err(INVALID);
    }
    Ok(manager)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SurfaceProgress {
    pub loaded: usize,
    pub total: usize,
    pub triangles: usize,
    pub total_triangles: usize,
}

// Check between parts. A large part can also stop during construction.
// Discard the complete scene after either stop.
fn load_parts<T>(
    parts: Vec<T>,
    triangles: impl Fn(&T) -> usize,
    stop: impl Fn() -> bool,
    mut load: impl FnMut(T) -> Result<bool>,
    mut completed: impl FnMut(SurfaceProgress) -> bool,
) -> Result<bool> {
    let mut counts = SurfaceProgress {
        loaded: 0,
        total: parts.len(),
        triangles: 0,
        total_triangles: parts.iter().map(&triangles).sum(),
    };
    for part in parts {
        if stop() {
            return Ok(false);
        }
        let size = triangles(&part);
        if !load(part)? {
            return Ok(false);
        }
        counts.loaded += 1;
        counts.triangles += size;
        if !completed(counts) {
            return Ok(false);
        }
    }
    Ok(!stop())
}

pub(crate) fn restore(
    builder: &mut WorldBuilder,
    game: &Path,
    cache: Cache,
    engine: u64,
    track: u64,
    stop: fn() -> bool,
    progress: impl FnMut(SurfaceProgress) -> bool,
) -> Result<Option<BTreeMap<i32, Json>>> {
    let Cache {
        identity,
        scene,
        embedded,
        ..
    } = cache;
    let content = game.ancestors().nth(3).ok_or(INVALID)?.join("Content");
    if !embedded
        && fs::canonicalize(identity.install).map_err(|_| INVALID)?
            != fs::canonicalize(game).map_err(|_| INVALID)?
    {
        return Err(INVALID);
    }
    if verify_packages(&content, &identity.packages).is_err()
        && (!embedded
            || !crate::reference_files::package_match(&content.join("Paks"), &identity.track)
                .map_err(|_| INVALID)?)
    {
        return Err(INVALID);
    }
    let blob = fs::read(
        content
            .join("Cache")
            .join(&identity.track)
            .join("fastlane.ai"),
    )
    .map_err(|_| INVALID)?;
    if format!("{:x}", Sha256::digest(&blob)) != identity.line {
        return Err(INVALID);
    }
    let manager = create_manager(builder, engine, track)?;
    builder.load_line(manager + 0xf8, &blob, scene.lane)?;
    builder.routes(
        track,
        Routes {
            routes: scene.routes,
            merge: scene.merge,
            pit_grid: scene.pit_grid,
        },
    )?;
    let core = builder.g.read::<u64>(engine + 0x228)?;
    if !load_parts(
        scene.surfaces,
        surface::Surface::triangles,
        stop,
        |s| {
            builder
                .surface(core, track, s, Some(stop))
                .map(|p| p.is_some())
        },
        progress,
    )? {
        return Ok(None);
    }
    builder.environment(engine, track, scene.environment)?;
    builder.vector(track + 0x88, &scene.brakes)?;
    Ok(Some(scene.models))
}

#[test]
fn stop_before_the_first_surface_between_surfaces_and_after_the_last_surface() {
    use std::cell::Cell;
    for limit in 0..=4 {
        let loaded = Cell::new(0);
        let mut counts = Vec::new();
        let done = load_parts(
            vec![0, 1, 2],
            |i| [90, 9, 1][*i],
            || loaded.get() == limit,
            |i| {
                assert_eq!(loaded.get(), i);
                loaded.set(i + 1);
                Ok(true)
            },
            |done| {
                assert_eq!(done.total, 3);
                assert_eq!(done.total_triangles, 100);
                assert_eq!(done.triangles, [90, 99, 100][done.loaded - 1]);
                counts.push(done.loaded);
                true
            },
        )
        .unwrap();
        assert_eq!(loaded.get(), limit.min(3));
        assert_eq!(counts, (1..=loaded.get()).collect::<Vec<_>>());
        assert_eq!(done, limit > 3);
    }
    assert!(load_parts(
        vec![1],
        |_| 1,
        || false,
        |_| Err(INVALID),
        |_| unreachable!()
    )
    .is_err());
    let completed = load_parts(
        vec![1, 2],
        |_| 1,
        || false,
        |index| {
            assert_eq!(index, 1);
            Ok(false)
        },
        |_| unreachable!(),
    )
    .unwrap();
    assert!(!completed);
    assert!(!load_parts(
        vec![1, 2],
        |_| 1,
        || false,
        |i| {
            assert_eq!(i, 1);
            Ok(true)
        },
        |_| false
    )
    .unwrap());
}
