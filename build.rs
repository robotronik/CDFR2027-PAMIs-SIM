use std::path::{Path, PathBuf};
use std::{env, fs};

// Uses the firmwares' real code, never copies: both repos are cloned next to this one, or given by
// BRAIN_DIR and CONTROL_DIR
fn main() {
    let brain = firmware("BRAIN_DIR", "CDFR2027-PAMIs-CODE-Brain");
    let control = firmware("CONTROL_DIR", "CDFR2027-PAMIs-CODE-Control");
    compile_pathfinding(&brain.join("components"));
    include_control_law(&control.join("src/motor_control"));
}

fn firmware(variable: &str, repo: &str) -> PathBuf {
    println!("cargo::rerun-if-env-changed={variable}");
    let directory = env::var(variable).unwrap_or(format!("../{repo}"));
    fs::canonicalize(&directory).unwrap_or_else(|_| {
        panic!("{directory} not found: clone {repo} next to this repo, or set {variable}")
    })
}

fn compile_pathfinding(components: &Path) {
    let includes = ["pathfinding/src", "pathfinding/include", "pami/include"]
        .map(|directory| components.join(directory));
    println!("cargo::rerun-if-changed=src/brain.cpp");
    for include in &includes {
        println!("cargo::rerun-if-changed={}", include.display());
    }
    cc::Build::new()
        .cpp(true)
        .std("c++20")
        .includes(&includes)
        .file("src/brain.cpp")
        .compile("brain");
}

// #[path] can't read a variable, so the modules are declared in a generated file (see src/firmware.rs)
fn include_control_law(motor_control: &Path) {
    let modules = ["control_law", "robot_state"].map(|module| {
        let file = motor_control.join(format!("{module}.rs"));
        println!("cargo::rerun-if-changed={}", file.display());
        format!("#[allow(dead_code)]\n#[path = {file:?}]\npub mod {module};\n")
    });
    let generated = Path::new(&env::var("OUT_DIR").unwrap()).join("firmware.rs");
    fs::write(generated, modules.concat()).unwrap();
}
