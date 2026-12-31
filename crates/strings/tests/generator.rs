// SPDX-License-Identifier: Apache-2.0
use sweepersim_strings::Table;

const EN: &str = r#"
[term]
linux_cpu = "Linux CPU"
[cmd]
run = { text = "Run now", title = "Run Now" }
quit = { text = "Leave", windows = "Exit \"now\" <&>" }
[panel]
lines = { args = { n = "int" }, plural = "n", one = "{n} line", other = "{n} lines" }
poses = { args = { n = "int", m = "int", who = "str" }, plural = "n", one = "{who}: {n} of {m} pose, 100%", other = "{who}: {n} of {m} poses, 100%" }
row = { args = { chip = "str", core = "str" }, text = "Linux CPU · {chip} ({core})" }
[engine.processor]
no_emulator = { args = { processor = "term", chip = "str" }, text = "The {processor} ({chip}) cannot be emulated yet." }
"#;

const RO: &str = r#"
[term]
linux_cpu = "procesorul Linux"
[cmd]
run = "Pornește"
quit = "Ieși"
[panel]
lines = { one = "{n} linie", few = "{n} linii", other = "{n} de linii" }
poses = { one = "{n} din {m} poziție ({who})", few = "{n} din {m} poziții ({who})", other = "{n} din {m} de poziții ({who})" }
row = "{core} · {chip}"
[engine.processor]
no_emulator = "{processor} ({chip}) nu poate fi încă emulat."
"#;

fn error(en: &str, ro: &str) -> String {
    Table::parse(&[("en", en), ("ro", ro)])
        .err()
        .expect("the table must be refused")
}

#[test]
fn a_missing_translation_is_named() {
    let ro = RO.replace("quit = \"Ieși\"\n", "");
    assert_eq!(error(EN, &ro), "ro.toml: `cmd.quit` has no translation.");
    let ro = RO.replace("few = \"{n} linii\", ", "");
    assert_eq!(
        error(EN, &ro),
        "ro.toml: `panel.lines` lacks the plural form `few`."
    );
}

#[test]
fn an_unknown_key_is_named() {
    let ro = RO.replace("[cmd]", "[cmd]\nfly = \"Zboară\"");
    assert_eq!(
        error(EN, &ro),
        "ro.toml: `cmd.fly` is not a key of en.toml."
    );
    let en = EN.replace("title = \"Run Now\"", "tooltip = \"x\"");
    assert_eq!(
        error(&en, RO),
        "en.toml: `cmd.run` has the unknown field `tooltip`."
    );
}

#[test]
fn a_wrong_placeholder_is_named() {
    let ro = RO.replace("{core} · {chip}", "{core} · {cip}");
    assert_eq!(
        error(EN, &ro),
        "ro.toml: `panel.row` uses the placeholder `{cip}`, which en.toml does not declare.\n\
         ro.toml: `panel.row` does not use the placeholder `{chip}`."
    );
    let en = EN.replace("({core})\"", "({cor})\"");
    assert!(error(&en, RO).starts_with("en.toml: `panel.row` uses the placeholder `{cor}`"));
    let en = EN.replace("({core})\"", "({core}) {\"");
    assert_eq!(
        error(&en, RO),
        "en.toml: `panel.row` has a brace that is not a placeholder."
    );
}

#[test]
fn title_case_changes_case_only() {
    let en = EN.replace("\"Run Now\"", "\"Run It\"");
    assert_eq!(
        error(&en, RO),
        "en.toml: `cmd.run`: `title` differs from `text` in more than case."
    );
}

#[test]
fn a_reference_to_a_missing_key_is_named() {
    let table = Table::parse(&[("en", EN)]).unwrap();
    table
        .check_references("a.xaml", r#"<Button Content="$(cmd.run)"/>"#)
        .unwrap();
    assert_eq!(
        table
            .check_references("a.xaml", "x\n\"$(cmd.walk)\" \"$(panel.row)\"")
            .unwrap_err(),
        "a.xaml:2: `cmd.walk` is not a key of en.toml.\n\
         a.xaml:2: `panel.row` needs values, so markup cannot use it."
    );
}

#[test]
fn each_platform_gets_its_variant() {
    let table = Table::parse(&[("en", EN), ("ro", RO)]).unwrap();
    let catalog = table.xcstrings();
    assert!(catalog.contains("Run Now") && !catalog.contains("Exit"));
    let po = table.po("ro");
    assert!(
        po.contains("msgctxt \"cmd.run\"\nmsgid \"Run Now\"\nmsgstr \"Pornește\""),
        "{po}"
    );
    assert!(
        po.contains("msgid \"{n} line\"\nmsgid_plural \"{n} lines\"\nmsgstr[0] \"{n} linie\""),
        "{po}"
    );
}

fn rustc(dir: &std::path::Path, name: &str, source: &str, args: &[&str]) {
    std::fs::write(dir.join(name), source).unwrap();
    let status = std::process::Command::new(std::env::var_os("RUSTC").unwrap_or("rustc".into()))
        .current_dir(dir)
        .args([
            "--edition",
            "2021",
            "-D",
            "warnings",
            "-A",
            "dead_code",
            name,
        ])
        .args(args)
        .status()
        .unwrap();
    assert!(status.success(), "{name} does not compile");
}

#[test]
fn the_rust_outputs_compile_and_fill_in_values() {
    let table = Table::parse(&[("en", EN), ("ro", RO)]).unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    std::fs::write(dir.join("windows.rs"), table.windows_rs()).unwrap();
    std::fs::write(dir.join("engine.rs"), table.engine_rs()).unwrap();
    let main = r#"
mod windows;
mod engine;
fn main() {
    use windows as s;
    assert_eq!(s::cmd_run(), "Run now");
    assert_eq!(s::cmd_quit(), "Exit \"now\" <&>");
    assert_eq!(s::panel_lines(1), "1 line");
    assert_eq!(s::panel_lines(0), "0 lines");
    assert_eq!(s::panel_poses("{m}", 2, 5), "{m}: 2 of 5 poses, 100%");
    assert_eq!(s::xaml("<a b=\"$(cmd.quit)\"/>"), "<a b=\"Exit &quot;now&quot; &lt;&amp;>\"/>");
    let m = engine::Message::ProcessorNoEmulator { processor: engine::Term::LinuxCpu, chip: "X1" };
    assert_eq!(m.code(), "processor.no_emulator");
    assert_eq!(m.text(), "The Linux CPU (X1) cannot be emulated yet.");
    assert_eq!(m.args(), [("processor", "term.linux_cpu".to_string()), ("chip", "X1".to_string())]);
    let args = [("processor", "term.linux_cpu"), ("chip", "X1")];
    assert_eq!(s::engine(m.code(), &args).unwrap(), m.text());
    assert_eq!(s::engine("processor.new", &args), None);
    s::set_language("ro-RO");
    assert_eq!(s::cmd_run(), "Pornește");
    for (n, text) in [(0, "0 linii"), (1, "1 linie"), (2, "2 linii"), (19, "19 linii"), (20, "20 de linii"), (101, "101 linii")] {
        assert_eq!(s::panel_lines(n), text);
    }
    assert_eq!(s::panel_row("R16", "A7"), "A7 · R16");
    assert_eq!(s::engine(m.code(), &args).unwrap(), "procesorul Linux (X1) nu poate fi încă emulat.");
}
"#;
    rustc(dir, "main.rs", main, &["-o", "main"]);
    assert!(std::process::Command::new(dir.join("main"))
        .status()
        .unwrap()
        .success());
    // Linking needs libintl; the run with it is a separate check.
    rustc(
        dir,
        "gtk.rs",
        &table.gtk_rs(),
        &["--crate-type", "lib", "--emit", "metadata"],
    );
}

#[test]
fn the_shipped_table_is_sound_and_compiles() {
    let strings = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../gui/strings");
    let table = Table::load(&strings).unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("shipped");
    std::fs::create_dir_all(&dir).unwrap();
    for (name, source) in [
        ("windows.rs", table.windows_rs()),
        ("gtk.rs", table.gtk_rs()),
        ("engine.rs", table.engine_rs()),
    ] {
        rustc(
            &dir,
            name,
            &source,
            &["--crate-type", "lib", "--emit", "metadata"],
        );
    }
}
