//! End-to-end tests of the `nbody-cli` binary.

use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use nbody_io::SnapshotReader;

const BIN: &str = env!("CARGO_BIN_EXE_nbody-cli");

/// A fresh, empty directory for one test.
fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("nbody-cli-test-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

fn run(args: &[&str]) -> Output {
    let out = Command::new(BIN).args(args).output().unwrap();
    assert!(
        out.status.success(),
        "nbody-cli {args:?} failed:\n{}",
        String::from_utf8_lossy(&out.stderr)
    );
    out
}

fn path_str(p: &Path) -> &str {
    p.to_str().unwrap()
}

#[test]
fn writes_binary_snapshots_and_diagnostics() {
    let dir = temp_dir("binary");
    let snaps = dir.join("nested/out.bin");
    let diag = dir.join("diag.csv");
    run(&[
        "run",
        "--scenario",
        "figure-eight",
        "--steps",
        "100",
        "--snapshot-every",
        "10",
        "--diagnostics-every",
        "25",
        "--out",
        path_str(&snaps),
        "--log",
        path_str(&diag),
        "--quiet",
    ]);

    let mut reader = SnapshotReader::new(File::open(&snaps).unwrap()).unwrap();
    assert_eq!(reader.masses(), &[1.0, 1.0, 1.0]);
    let frames: Vec<_> = reader.by_ref().map(Result::unwrap).collect();
    assert_eq!(frames.len(), 11);
    assert_eq!(frames[0].step, 0);
    assert_eq!(frames[10].step, 100);
    assert!((frames[10].time - 0.1).abs() < 1e-12);

    let log = std::fs::read_to_string(&diag).unwrap();
    let steps: Vec<&str> = log
        .lines()
        .skip(1)
        .map(|l| l.split(',').next().unwrap())
        .collect();
    assert_eq!(steps, ["0", "25", "50", "75", "100"]);
}

#[test]
fn writes_csv_when_extension_is_csv() {
    let dir = temp_dir("csv");
    let snaps = dir.join("out.csv");
    run(&[
        "run",
        "--scenario",
        "plummer",
        "--n",
        "10",
        "--steps",
        "4",
        "--snapshot-every",
        "2",
        "--out",
        path_str(&snaps),
        "--quiet",
    ]);
    let text = std::fs::read_to_string(&snaps).unwrap();
    assert!(text.starts_with("step,time,id,x,y,z\n"));
    assert_eq!(text.lines().count(), 1 + 3 * 10);
}

#[test]
fn same_seed_gives_identical_output() {
    let dir = temp_dir("seed");
    let run_with_seed = |seed: &str, name: &str| {
        let path = dir.join(name);
        run(&[
            "run",
            "-s",
            "plummer",
            "-n",
            "50",
            "--steps",
            "5",
            "--seed",
            seed,
            "-o",
            path_str(&path),
            "-q",
        ]);
        std::fs::read(path).unwrap()
    };
    assert_eq!(run_with_seed("1", "a.bin"), run_with_seed("1", "b.bin"));
    assert_ne!(run_with_seed("1", "a.bin"), run_with_seed("2", "c.bin"));
}

#[test]
fn printed_config_reproduces_the_run() {
    let dir = temp_dir("print-config");
    let args = [
        "run",
        "-s",
        "uniform-cube",
        "-n",
        "20",
        "--steps",
        "6",
        "--seed",
        "9",
        "--dt",
        "0.01",
        "-q",
    ];
    let printed = run(&[&args[..], &["--print-config"]].concat()).stdout;
    let config = dir.join("cfg.toml");
    std::fs::write(&config, printed).unwrap();

    let a = dir.join("a.bin");
    let b = dir.join("b.bin");
    run(&[&args[..], &["-o", path_str(&a)]].concat());
    run(&["run", "-c", path_str(&config), "-o", path_str(&b), "-q"]);
    assert_eq!(std::fs::read(a).unwrap(), std::fs::read(b).unwrap());
}

#[test]
fn every_example_config_runs() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    let dir = temp_dir("examples");
    let mut count = 0;
    for entry in std::fs::read_dir(examples).unwrap() {
        let path = entry.unwrap().path();
        if path.extension().is_none_or(|e| e != "toml") {
            continue;
        }
        let stem = path.file_stem().unwrap().to_str().unwrap();
        let snaps = dir.join(format!("{stem}.bin"));
        let diag = dir.join(format!("{stem}.csv"));
        let mut args = vec!["run", "-c", path_str(&path), "--steps", "3", "-q"];
        args.extend(["-o", path_str(&snaps), "-l", path_str(&diag)]);
        // Keep the many-body examples small.
        if !["two_body", "figure_eight", "inner_solar_system"].contains(&stem) {
            args.extend(["-n", "20"]);
        }
        run(&args);
        assert!(snaps.exists() && diag.exists(), "{stem}");
        count += 1;
    }
    assert_eq!(count, 6);
}

#[test]
fn bad_input_fails_with_a_message() {
    for args in [
        &["run"][..],
        &["run", "-s", "nope"],
        &["run", "-s", "figure_eight", "-n", "4"],
        &["run", "-s", "plummer", "--dt", "0"],
        &["run", "-c", "/definitely/not/here.toml"],
    ] {
        let out = Command::new(BIN).args(args).output().unwrap();
        assert!(!out.status.success(), "{args:?} should fail");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(stderr.starts_with("Error:"), "{args:?}: {stderr}");
    }
}
