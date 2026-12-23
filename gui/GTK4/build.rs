// SPDX-License-Identifier: Apache-2.0
fn main() {
    let root = std::path::PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!(
        "cargo:rustc-link-search=native={}",
        root.ancestors()
            .nth(2)
            .unwrap()
            .join("target/release")
            .display()
    );
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN");
    println!("cargo:rustc-link-lib=GL");
}
