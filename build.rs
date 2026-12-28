use std::path::{Path, PathBuf};
use std::{env, fs};

// Uses the firmwares' real code, never copies: both repos are cloned next to this one, or given by
// BRAIN_DIR and CONTROL_DIR
fn main() {
    let brain = firmware_repo("BRAIN_DIR", "CDFR2027-PAMIs-CODE-Brain");
    let control = firmware_repo("CONTROL_DIR", "CDFR2027-PAMIs-CODE-Control");
    compile_brain(&brain.join("components"));
    include_control_law(&control.join("src/motor_control"));
}

fn firmware_repo(variable: &str, repo: &str) -> PathBuf {
    println!("cargo::rerun-if-env-changed={variable}");
    let directory = env::var(variable).unwrap_or(format!("../{repo}"));
    fs::canonicalize(&directory).unwrap_or_else(|_| {
        panic!("{directory} not found: clone {repo} next to this repo, or set {variable}")
    })
}

fn compile_brain(components: &Path) {
    let includes = [
        "pathfinding/src",
        "pathfinding/include",
        "pami/include",
        "logic/include",
        "lidar/include",
        "mastLink/include",
    ]
    .map(|directory| components.join(directory));
    let scan = components.join("lidar/src/scan.cpp");
    let mast = components.join("mastLink/src/protocol.cpp");
    let pami = components.join("pami/src/Pami.cpp");
    let logic = components.join("logic/src");
    println!("cargo::rerun-if-changed=src/firmware/brain.cpp");
    println!("cargo::rerun-if-changed=src/firmware/protocol.cpp");
    println!("cargo::rerun-if-changed={}", logic.display());
    println!("cargo::rerun-if-changed={}", scan.display());
    println!("cargo::rerun-if-changed={}", mast.display());
    println!("cargo::rerun-if-changed={}", pami.display());
    for include in &includes {
        println!("cargo::rerun-if-changed={}", include.display());
    }
    cc::Build::new()
        .cpp(true)
        .std("c++20")
        .includes(&includes)
        .file("src/firmware/brain.cpp")
        .file("src/firmware/protocol.cpp")
        .file(scan)
        .file(mast)
        .file(pami)
        .files(logic_sources(&logic))
        // The empty phases of the roles don't use their parameter
        .flag_if_supported("-Wno-unused-parameter")
        .compile("brain");
}

// All of them but the task, that needs FreeRTOS
fn logic_sources(directory: &Path) -> Vec<PathBuf> {
    let files = fs::read_dir(directory).expect("the Brain has a logic component");
    let paths = files.map(|file| file.unwrap().path());
    paths.filter(|path| !path.ends_with("logicTask.cpp")).collect()
}

// #[path] can't read a variable, so the modules are declared in a generated file
fn include_control_law(motor_control: &Path) {
    let modules = ["control_law", "robot_state"].map(|module| {
        let file = motor_control.join(format!("{module}.rs"));
        println!("cargo::rerun-if-changed={}", file.display());
        format!("#[allow(dead_code)]\n#[path = {file:?}]\nmod {module};\n")
    });
    let generated = Path::new(&env::var("OUT_DIR").unwrap()).join("control.rs");
    fs::write(generated, modules.concat()).unwrap();
}
