// SPDX-License-Identifier: Apache-2.0
/// What the program's file says it is.
const VERSION: &str = include_str!("../../VERSION").trim_ascii();

fn main() {
    let base = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo:rustc-link-arg=/MANIFEST:EMBED");
    println!(
        "cargo:rustc-link-arg=/MANIFESTINPUT:{}",
        base.join("app.manifest").display()
    );
    // Resource 1: Explorer, the task bar and `set_icon` use it.
    println!("cargo:rerun-if-changed=SweeperSim.ico");
    if std::env::var_os("CARGO_CFG_WINDOWS").is_some() {
        // MAJOR.MINOR.PATCH, in the upper three of the resource's four words.
        let number = VERSION.split('.').fold(0, |all, part| {
            all << 16
                | part
                    .parse::<u64>()
                    .expect("VERSION holds MAJOR.MINOR.PATCH")
        }) << 16;
        winresource::WindowsResource::new()
            .set_icon("SweeperSim.ico")
            .set("ProductName", "SweeperSim")
            .set("FileDescription", "SweeperSim")
            .set("FileVersion", VERSION)
            .set("ProductVersion", VERSION)
            .set_version_info(winresource::VersionInfo::FILEVERSION, number)
            .set_version_info(winresource::VersionInfo::PRODUCTVERSION, number)
            .compile()
            .expect("compile the icon resource");
    }
}
