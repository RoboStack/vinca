//! `rosdistro_snapshot.yaml`: every release of a distribution (or one package and
//! its dependencies) pinned with its direct ROS dependencies, so that recipes are
//! generated from fixed releases and without walking rosdistro again.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

use fs_err as fs;
use miette::Diagnostic;
use pixi_build_ros::package_xml::PackageXml;
use rayon::prelude::*;
use serde::Serialize;
use thiserror::Error;

use crate::config::SnapshotEntry;
use crate::distro::{self, Distro, Rosdistro, client, is_release_repo, parse_package, strip_git};

#[derive(Debug, Error, Diagnostic)]
pub enum Error {
    #[error(transparent)]
    #[diagnostic(transparent)]
    Distro(#[from] distro::Error),
    #[error("{pkg}: failed to read its package.xml")]
    Dependencies { pkg: String, source: distro::Error },
    #[error("failed to read these package.xml files:\n{}", .0.join("\n"))]
    #[diagnostic(help(
        "no snapshot was written; try again, or leave out a package that is really gone with --allow-missing <package>"
    ))]
    Unreadable(Vec<String>),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error("invalid snapshot {}", path.display())]
    Parse { path: std::path::PathBuf, source: serde_yaml::Error },
    #[error(transparent)]
    Yaml(#[from] serde_yaml::Error),
}

type Result<T, E = Error> = std::result::Result<T, E>;

/// Keys in the order vinca-snapshot (PyYAML, sorted) wrote them.
#[derive(Debug, Serialize)]
struct Entry {
    dependencies: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    repository: Option<String>,
    tag: String,
    url: String,
    version: String,
}

/// The direct dependencies of a package that are `released` (in the distribution):
/// every dependency type (`depend` included), conditions evaluated.
fn direct_depends(xml: &PackageXml, released: impl Fn(&str) -> bool) -> BTreeSet<String> {
    let d = &xml.dependencies;
    [
        &d.buildtool_depends,
        &d.buildtool_export_depends,
        &d.build_depends,
        &d.build_export_depends,
        &d.run_depends,
        &d.test_depends,
        &d.exec_depends,
        &d.depend,
    ]
    .into_iter()
    .flatten()
    .filter(|dep| dep.is_active() && released(&dep.name))
    .map(|dep| dep.name.clone())
    .collect()
}

/// The snapshot of the entries. One that couldn't be read is an error, as leaving it
/// out looks like a removed release, unless it is in `allow_missing`.
fn collect(
    entries: Vec<(String, Result<Entry, distro::Error>)>,
    allow_missing: &BTreeSet<String>,
) -> Result<BTreeMap<String, Entry>> {
    let mut snapshot = BTreeMap::new();
    let mut unreadable = vec![];
    for (pkg, entry) in entries {
        match entry {
            Ok(e) => {
                snapshot.insert(pkg, e);
            }
            Err(e) if allow_missing.contains(&pkg) => {
                eprintln!("warning: leaving out {pkg}: {}", crate::chain(&e));
            }
            Err(e) => unreadable.push(format!("{pkg}: {}", crate::chain(&e))),
        }
    }
    if unreadable.is_empty() { Ok(snapshot) } else { Err(Error::Unreadable(unreadable)) }
}

/// A released package and its released dependencies, transitively.
fn with_dependencies(
    root: &str,
    released: impl Fn(&str) -> bool,
    parse: impl Fn(&str) -> Result<PackageXml, distro::Error>,
    allow_missing: &BTreeSet<String>,
) -> Result<BTreeSet<String>> {
    if !released(root) {
        return Err(distro::Error::NotReleased(root.to_string()).into());
    }
    let mut todo = vec![root.to_string()];
    let mut names = BTreeSet::new();
    while let Some(p) = todo.pop() {
        if names.insert(p.clone()) {
            match parse(&p) {
                Ok(xml) => todo.extend(direct_depends(&xml, &released)),
                Err(_) if allow_missing.contains(&p) => {}
                Err(e) => return Err(e.into()),
            }
        }
    }
    Ok(names)
}

pub fn write(
    distro: &str,
    rosdistro_ref: Option<&str>,
    package: Option<&str>,
    allow_missing: &BTreeSet<String>,
    out: &Path,
) -> Result<()> {
    let client = client()?;
    let rd = Rosdistro::load(&client, distro, rosdistro_ref)?;
    let env = rd.condition_env(distro);
    let parse = |pkg: &str| parse_package(&rd.package_xml(&client, pkg)?, pkg, &env);
    let released = |n: &str| rd.releases.contains_key(n);

    let names = match package {
        Some(root) => with_dependencies(root, released, parse, allow_missing)?,
        None => rd.releases.keys().cloned().collect(),
    };
    let entries: Vec<(String, Result<Entry, distro::Error>)> = names
        .into_par_iter()
        .map(|pkg| {
            let rel = &rd.releases[&pkg];
            let entry = parse(&pkg).map(|xml| Entry {
                dependencies: direct_depends(&xml, released).into_iter().collect(),
                repository: rel.source_url.as_deref().filter(|u| !is_release_repo(u)).map(strip_git),
                tag: rel.tag.clone(),
                url: rel.url.clone(),
                version: rel.version.clone(),
            });
            (pkg, entry)
        })
        .collect();
    let snapshot = collect(entries, allow_missing)?;
    let at = rosdistro_ref.map(|r| format!(" at rosdistro {r}")).unwrap_or_default();
    let header =
        format!("# Snapshot generated by vinca {} for distro {distro}{at}\n", env!("CARGO_PKG_VERSION"));
    fs::write(out, header + &serde_yaml::to_string(&snapshot)?)?;
    eprintln!("{} packages written to {}", snapshot.len(), out.display());
    Ok(())
}

/// Add the dependencies to the entries of an existing snapshot that have none
/// (written before vinca-snapshot recorded them), from the package.xml of each
/// entry's pinned release; versions and everything else stay as they are.
pub fn fill_dependencies(distro: &str, path: &Path) -> Result<()> {
    use serde_yaml::{Mapping, Value};
    let client = client()?;
    let rd = Rosdistro::load(&client, distro, None)?;
    let env = rd.condition_env(distro);
    let text = fs::read_to_string(path)?;
    let header: String = text.lines().take_while(|l| l.starts_with('#')).map(|l| format!("{l}\n")).collect();
    let invalid = |source: serde_yaml::Error| Error::Parse { path: path.into(), source };
    let mut snapshot: Mapping = serde_yaml::from_str(&text).map_err(invalid)?;
    let names: BTreeSet<String> = snapshot.keys().filter_map(|k| k.as_str().map(String::from)).collect();
    let released = |n: &str| names.contains(n) || rd.releases.contains_key(n);
    let missing: Vec<(String, SnapshotEntry)> = snapshot
        .iter()
        .filter(|(_, v)| v.get("dependencies").is_none())
        .map(|(k, v)| {
            Ok((
                k.as_str().unwrap_or_default().to_string(),
                serde_yaml::from_value(v.clone()).map_err(invalid)?,
            ))
        })
        .collect::<Result<_>>()?;
    let filled: Vec<(String, Result<Vec<String>, distro::Error>)> = missing
        .into_par_iter()
        .map(|(pkg, entry)| {
            let deps = (|| {
                let xml = distro::text(&client, &Distro::raw_url(&entry)?)?;
                Ok(direct_depends(&parse_package(&xml, &pkg, &env)?, released).into_iter().collect())
            })();
            (pkg, deps)
        })
        .collect();
    let n = filled.len();
    for (pkg, deps) in filled {
        let deps = deps.map_err(|source| Error::Dependencies { pkg: pkg.clone(), source })?;
        let entry = snapshot.get_mut(pkg.as_str()).and_then(Value::as_mapping_mut).unwrap();
        let mut with = Mapping::new();
        with.insert("dependencies".into(), Value::Sequence(deps.into_iter().map(Value::String).collect()));
        with.extend(std::mem::take(entry));
        *entry = with;
    }
    fs::write(path, header + &serde_yaml::to_string(&snapshot)?)?;
    eprintln!("dependencies added to {n} entries of {}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unreadable_packages_are_an_error_unless_allowed() {
        let entries = || {
            let entry = Entry {
                dependencies: vec![],
                repository: None,
                tag: "1".into(),
                url: "u".into(),
                version: "1".into(),
            };
            let gone = |pkg: &str| (pkg.to_string(), Err(distro::Error::NoPackageXml(pkg.into())));
            vec![("a".to_string(), Ok(entry)), gone("b"), gone("c")]
        };
        let allow = |names: &[&str]| names.iter().map(|n| n.to_string()).collect();
        insta::assert_snapshot!(collect(entries(), &allow(&["b"])).unwrap_err(), @"
        failed to read these package.xml files:
        c: no package.xml for c
        ");
        let snapshot = collect(entries(), &allow(&["b", "c"])).unwrap();
        assert_eq!(snapshot.keys().collect::<Vec<_>>(), ["a"]);
    }

    #[test]
    fn root_package_has_to_be_released() {
        let released = |n: &str| n == "a";
        let parse = |pkg: &str| Err(distro::Error::NoPackageXml(pkg.into()));
        let allow = BTreeSet::from(["a".to_string(), "typo".to_string()]);
        assert_eq!(
            with_dependencies("a", released, parse, &allow).unwrap(),
            BTreeSet::from(["a".to_string()])
        );
        insta::assert_snapshot!(with_dependencies("typo", released, parse, &allow).unwrap_err(), @"typo is not released");
    }
}
