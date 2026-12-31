// SPDX-License-Identifier: Apache-2.0
//! What is put into guest memory before boot.
use super::*;

#[test]
fn explicitly_supplied_image_keeps_its_bytes_and_length_checks() {
    let root =
        std::env::temp_dir().join(format!("sweepersim-custom-kernel-{}", std::process::id()));
    std::fs::create_dir_all(&root).unwrap();
    let file = root.join("custom");
    let config = Config {
        robot: crate::description::s50().clone(),
        library: None,
        paced_link: false,
        boot: BootSource::Directory(root.clone()),
        kernel: Some(file.clone()),
        scene: String::new(),
        magnetic_field_ut: None,
        unicorn_lib: PathBuf::new(),
        shim_dir: PathBuf::new(),
        worker: None,
        end: None,
        press_at: None,
        realtime: false,
        parallel: true,
        trace: false,
        ap_speed: ApSpeed::default(),
        map_saving: false,
        chip_id_file: None,
    };
    let synthetic = b"synthetic custom input";
    std::fs::write(&file, synthetic).unwrap();
    assert_eq!(kernel(&config).unwrap(), synthetic);
    std::fs::write(&file, &synthetic[..3]).unwrap();
    assert!(kernel(&config).unwrap_err().to_string().contains("length"));
    std::fs::remove_dir_all(&root).unwrap();
}

/// A minimal version 17 blob: one root node with the given properties.
fn tree(properties: &[(&str, &[u8])]) -> Vec<u8> {
    let mut strings = Vec::new();
    let mut body = vec![0, 0, 0, 1, 0, 0, 0, 0];
    for (name, value) in properties {
        body.extend(3u32.to_be_bytes());
        body.extend((value.len() as u32).to_be_bytes());
        body.extend((strings.len() as u32).to_be_bytes());
        body.extend(*value);
        body.resize((body.len() + 3) & !3, 0);
        strings.extend(name.as_bytes());
        strings.push(0);
    }
    body.extend([0, 0, 0, 2, 0, 0, 0, 9]);
    let mut blob = DTB_MAGIC.to_vec();
    for word in [
        40 + body.len() + strings.len(),
        40,
        40 + body.len(),
        40,
        17,
        16,
        0,
        strings.len(),
        body.len(),
    ] {
        blob.extend((word as u32).to_be_bytes());
    }
    blob.extend(body);
    blob.extend(strings);
    blob
}

#[test]
fn a_device_tree_gets_the_initramfs_range_and_nothing_else_changes() {
    let empty: [(&str, &[u8]); 3] = [
        ("model", b"x\0"),
        ("linux,initrd-start", &[0; 4]),
        ("linux,initrd-end", &[0; 8]),
    ];
    let mut blob = tree(&empty);
    set_initrd_range(&mut blob, 0x4800_0000, 0x1234).unwrap();
    let filled: [(&str, &[u8]); 3] = [
        ("model", b"x\0"),
        ("linux,initrd-start", &0x4800_0000u32.to_be_bytes()),
        ("linux,initrd-end", &0x4800_1234u64.to_be_bytes()),
    ];
    assert_eq!(blob, tree(&filled));
    let mut missing = tree(&[("linux,initrd-start", &[0; 4])]);
    assert!(set_initrd_range(&mut missing, 0x4800_0000, 1)
        .unwrap_err()
        .to_string()
        .contains("initrd-end"));
    assert!(set_initrd_range(&mut blob[..50], 0x4800_0000, 1).is_err());
}

#[test]
fn diagnostic_copy_in_the_stock_slot_is_refused() {
    let root = std::env::temp_dir().join(format!(
        "sweepersim-synthetic-kernel-{}",
        std::process::id()
    ));
    std::fs::create_dir_all(&root).unwrap();
    let config = Config {
        robot: crate::description::s50().clone(),
        library: None,
        paced_link: false,
        boot: BootSource::Directory(root.clone()),
        kernel: None,
        scene: String::new(),
        magnetic_field_ut: None,
        unicorn_lib: PathBuf::new(),
        shim_dir: PathBuf::new(),
        worker: None,
        end: None,
        press_at: None,
        realtime: false,
        parallel: true,
        trace: false,
        ap_speed: ApSpeed::default(),
        map_saving: false,
        chip_id_file: None,
    };
    let at = 0xc076_c614usize - 0xc000_8000;
    let mut diagnostic = vec![0x5a; at + 16];
    diagnostic[at..at + 4].copy_from_slice(&0xe3e0_0012u32.to_le_bytes());
    diagnostic[at + 4..at + 8].copy_from_slice(&0xe12f_ff1eu32.to_le_bytes());
    std::fs::write(root.join("Image"), &diagnostic).unwrap();
    let refused = kernel(&config).err().unwrap();
    let mut original = diagnostic.clone();
    original[at..at + 8].fill(0xa5);
    std::fs::write(root.join("Image"), &original).unwrap();
    let loaded = kernel(&config).unwrap();
    std::fs::remove_dir_all(&root).unwrap();
    assert!(refused.to_string().contains("diagnostic stub"));
    assert_eq!(loaded, original);
    assert_ne!(image_sha256(&loaded), image_sha256(&diagnostic));
    assert!(check_stock_image(&loaded[..at])
        .unwrap_err()
        .to_string()
        .contains("too short"));
}

#[test]
fn sha256_matches_the_published_vectors() {
    // FIPS 180-2, appendix B, and the digest of nothing.
    for (data, digest) in [
        (
            vec![],
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        ),
        (
            b"abc".to_vec(),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        ),
        (
            b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq".to_vec(),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
        ),
        (
            vec![b'a'; 1_000_000],
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0",
        ),
    ] {
        assert_eq!(image_sha256(&data), digest, "{} bytes", data.len());
    }
}

#[test]
fn banner_digest_is_sha256_of_the_complete_buffer() {
    let expected = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
    let field =
        compass::WorldField::resolve("lidar 1 1 1 0 0 0 . magneticFieldUt=1,2,-3", None).unwrap();
    for (custom, source) in [(false, "default"), (true, "option")] {
        let mut out = String::new();
        let mut listen = |_, report: Report| {
            out += &report_lines::line(&report);
            out.push('\n');
            Ok(())
        };
        input_banner(
            &mut listen,
            &image_sha256(b"abc"),
            custom,
            &BootSource::Directory("boot".into()),
            field,
        )
        .unwrap();
        assert_eq!(out, format!(
            "Raw Image sha256={expected} source={source} · FEX · ATAGS · initramfs\nMAGNETIC_FIELD_UT 1,2,-3 source=scene\n"
        ));
    }
}

fn member(name: &[u8], data: &[u8]) -> Vec<u8> {
    let mut header = b"070701".to_vec();
    for field in 0..13 {
        let value = match field {
            6 => data.len(),
            11 => name.len() + 1,
            _ => 0,
        };
        header.extend_from_slice(format!("{value:08x}").as_bytes());
    }
    header.extend_from_slice(name);
    header.push(0);
    header.resize((header.len() + 3) & !3, 0);
    header.extend_from_slice(data);
    header.resize((header.len() + 3) & !3, 0);
    header
}

#[test]
fn init_is_replaced_in_place_and_other_members_keep_their_bytes() {
    let before = member(b"bin/tool", b"12345");
    let after = [member(b"etc/x", b"y"), member(b"TRAILER!!!", b"")].concat();
    let archive = [
        before.clone(),
        member(b"init", b"old script"),
        after.clone(),
    ]
    .concat();
    let result = initramfs(&archive, b"#!/bin/sh\nnew\n").unwrap();
    let expected = [before, member(b"init", b"#!/bin/sh\nnew\n"), after].concat();
    assert_eq!(result, expected);
    assert_eq!(initramfs(&result, b"x").unwrap().len() % 4, 0);
    assert!(initramfs(
        &[member(b"a", b"b"), member(b"TRAILER!!!", b"")].concat(),
        b"x"
    )
    .is_err());
    assert!(initramfs(&archive, b"").is_err());
    assert!(initramfs(b"070701", b"x").is_err());
}

#[test]
fn map_saving_is_seeded_right_after_the_data_partition_is_made() {
    let script =
        "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\nstart-services\n";
    let seeded = String::from_utf8(seed_map_saving(script.as_bytes()).unwrap()).unwrap();
    assert_eq!(
        seeded,
        "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\n\
         mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\nstart-services\n"
    );
    assert!(seed_map_saving(b"#!/bin/sh\nexit 0\n")
        .unwrap_err()
        .to_string()
        .contains("app/start"));
}
