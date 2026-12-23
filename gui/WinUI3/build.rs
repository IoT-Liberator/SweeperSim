// SPDX-License-Identifier: Apache-2.0
fn main() {
    let base = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!(
        "cargo:rustc-link-search=native={}",
        base.ancestors()
            .nth(2)
            .unwrap()
            .join("target/release")
            .display()
    );
    println!("cargo:rustc-link-arg=/MANIFEST:EMBED");
    println!(
        "cargo:rustc-link-arg=/MANIFESTINPUT:{}",
        base.join("app.manifest").display()
    );
    // Resource 1: Explorer, the task bar and `set_icon` use it.
    println!("cargo:rerun-if-changed=SweeperSim.ico");
    if std::env::var_os("CARGO_CFG_WINDOWS").is_some() {
        winresource::WindowsResource::new()
            .set_icon("SweeperSim.ico")
            .set("ProductName", "SweeperSim")
            .set("FileDescription", "SweeperSim")
            .compile()
            .expect("compile the icon resource");
    }
}
