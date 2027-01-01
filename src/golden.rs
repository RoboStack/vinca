//! The recipes of a small offline distribution (tests/fixture), against the ones
//! checked in under tests/fixture/expected/<platform>. The package.xml files come
//! from tests/fixture/package_xml as the rosdistro cache, so nothing is fetched.
//! After an intended change: `VINCA_UPDATE_GOLDEN=1 cargo test golden`.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use fs_err as fs;
use rattler_conda_types::Subdir;

use super::*;
use crate::distro::{Distro, LiveRelease, Rosdistro};

const FIXTURE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixture");

/// Every file under `dir` but the scripts (rendered build templates),
/// by relative path.
fn files(dir: &Path) -> BTreeMap<PathBuf, String> {
    fn walk(root: &Path, dir: &Path, out: &mut BTreeMap<PathBuf, String>) {
        for e in fs::read_dir(dir).unwrap() {
            let p = e.unwrap().path();
            if p.is_dir() {
                walk(root, &p, out);
            } else if !p.extension().is_some_and(|e| e == "sh" || e == "bat" || e == "ps1") {
                out.insert(p.strip_prefix(root).unwrap().into(), fs::read_to_string(&p).unwrap());
            }
        }
    }
    let mut out = BTreeMap::new();
    if dir.is_dir() {
        walk(dir, dir, &mut out);
    }
    out
}

fn config(platform: Subdir) -> config::Config {
    config::read(&Path::new(FIXTURE).join("humble/vinca.yaml"), platform).unwrap()
}

/// The snapshot's releases, with their package.xml as the cache's.
fn rosdistro(conf: &config::Config) -> Rosdistro {
    let mut rd =
        Rosdistro { ros1: false, python_version: 3, releases: Default::default(), xmls: Default::default() };
    for (name, e) in &conf.snapshot {
        let release = LiveRelease {
            url: e.url.clone(),
            tag: e.tag.clone().unwrap(),
            version: e.version.clone(),
            source_url: None,
        };
        rd.releases.insert(name.clone(), release);
        let xml = fs::read_to_string(Path::new(FIXTURE).join(format!("package_xml/{name}.xml"))).unwrap();
        rd.xmls.insert(name.clone(), xml);
    }
    rd
}

fn generate(platform: Subdir, out: &Path) {
    let conf = config(platform);
    let distro = Distro::new(&conf, rosdistro(&conf), distro::client().unwrap());
    let mut g = generate::Generator::new(&conf, &distro);
    write_recipes(&mut g, out).unwrap();
    assert!(g.unsatisfied.is_empty(), "unsatisfied: {:?}", g.unsatisfied);
}

#[test]
fn golden_recipes() {
    for platform in [Subdir::Linux64, Subdir::Win64] {
        let tmp = tempfile::tempdir().unwrap();
        let out = tmp.path().join("recipes");
        generate(platform, &out);
        let expected = Path::new(FIXTURE).join("expected").join(platform.as_str());
        if std::env::var_os("VINCA_UPDATE_GOLDEN").is_some() {
            let _ = fs::remove_dir_all(&expected);
            for (p, text) in files(&out) {
                fs::create_dir_all(expected.join(&p).parent().unwrap()).unwrap();
                fs::write(expected.join(&p), text).unwrap();
            }
        }
        let (got, want) = (files(&out), files(&expected));
        assert_eq!(got.keys().collect::<Vec<_>>(), want.keys().collect::<Vec<_>>(), "{platform}: files");
        for (p, text) in &got {
            assert_eq!(text, &want[p], "{platform}: {}", p.display());
        }
    }
}

#[test]
fn only_active_group_depends_add_their_members() {
    let conf = config(Subdir::Linux64);
    for (ros_version, active) in [(1, false), (2, true)] {
        let mut rd = rosdistro(&conf);
        for (pkg, tag) in [
            (
                "demo_cpp",
                format!("<group_depend condition=\"$ROS_VERSION == {ros_version}\">g</group_depend>"),
            ),
            ("demo_wrapped", "<member_of_group>g</member_of_group>".to_string()),
        ] {
            let xml = rd.xmls.get_mut(pkg).unwrap();
            *xml = xml.replace("  <export>", &format!("{tag}<export>"));
        }
        let distro = Distro::new(&conf, rd, distro::client().unwrap());
        let members = [distro.package("demo_wrapped").unwrap()];
        let recipe = generate::Generator::new(&conf, &distro).package("demo_cpp", &members).unwrap().unwrap();
        let requirements = serde_json::to_value(&recipe.recipe.requirements).unwrap();
        for section in ["host", "run"] {
            let added = requirements[section].as_array().unwrap().iter().any(|r| r == "ros2-demo-wrapped");
            assert_eq!(added, active, "{section}: {}", requirements[section]);
        }
    }
}
