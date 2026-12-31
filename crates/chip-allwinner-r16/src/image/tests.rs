// SPDX-License-Identifier: MIT OR Apache-2.0
use super::*;
use crate::testing::TempDir;
use sweepersim_mutated_input::{Fuzz, Overlay};

/// A kernel is any bytes to the loader; a long one crosses many blocks.
fn kernel() -> Vec<u8> {
    (0..300_001u32).map(|i| (i % 251) as u8).collect()
}

fn open(dir: &TempDir, image: &[u8]) -> Disk {
    Disk::open(&dir.file("emmc.img", image), false).unwrap()
}

/// A minimal device tree: a root with an empty /chosen.
fn device_tree() -> Vec<u8> {
    let mut dtb: Vec<u32> = vec![0xd00d_feed, 0, 56, 0, 40, 17, 16, 0, 0, 0, 0, 0, 0, 0];
    dtb.extend([
        1,
        0,
        1,
        u32::from_be_bytes(*b"chos"),
        u32::from_be_bytes(*b"en\0\0"),
        2,
        2,
        9,
    ]);
    dtb[1] = dtb.len() as u32 * 4;
    dtb[3] = dtb[1];
    dtb[9] = 8 * 4;
    dtb.iter().flat_map(|w| w.to_be_bytes()).collect()
}

fn tree() -> build::Tree {
    let mut tree = build::Tree::default();
    tree.file("boot/zImage-1", 0o644, kernel())
        .link("boot/zImage", "zImage-1")
        .directory("dev");
    tree
}

#[test]
fn a_built_image_gives_the_kernel_the_tree_and_the_command_line() {
    let dir = TempDir::new();
    let mut tree = tree();
    tree.file("boot/board.dtb", 0o644, device_tree());
    let env = [
        ("bootcmd", "run args; ext4load mmc 0:2 43000000 /boot/board.dtb; ext4load mmc 0:${part} 40008000 /boot/zImage; bootz 40008000 - 43000000"),
        ("args", "setenv bootargs console=${console} root=/dev/mmcblk0p2 rw"),
        ("console", "ttyS0,115200"),
        ("part", "2"),
    ];
    let mut disk = open(&dir, &build::disk(&env, &tree, 200).unwrap());
    let boot = load(&mut disk).unwrap();
    assert_eq!(boot.kernel, kernel());
    assert_eq!(boot.kernel_address, 0x4000_8000);
    assert_eq!(
        boot.command_line,
        "console=ttyS0,115200 root=/dev/mmcblk0p2 rw"
    );
    let Description::Dtb { blob, address } = boot.description else {
        panic!("a device tree")
    };
    assert_eq!(address, 0x4300_0000);
    assert!(blob
        .windows(boot.command_line.len())
        .any(|w| w == boot.command_line.as_bytes()));
    assert_eq!(
        u32::from_be_bytes(blob[4..8].try_into().unwrap()) as usize,
        blob.len()
    );
    // Setting it again replaces the property.
    let again = set_command_line(&blob, "x").unwrap();
    assert!(!again.windows(7).any(|w| w == b"console"));
}

/// The layout of an Allwinner card: a chain of logical partitions, the
/// vendor's partition table and U-Boot with its board script.
fn allwinner_image() -> Vec<u8> {
    let root = build::ext4(&tree(), 200).unwrap();
    let env = build::environment(&[
        ("bootcmd", "run setargs_mmc boot_normal"),
        (
            "setargs_mmc",
            "setenv bootargs root=${mmc_root} partitions=${partitions}",
        ),
        (
            "boot_normal",
            "ext4load mmc ${fat_num} 40008000 /boot/zImage;bootz 40008000",
        ),
        ("mmc_root", "/dev/mmcblk0p6"),
        ("fat_num", "2:6"),
    ])
    .unwrap();
    let (env_at, root_at) = (45_000u64, 46_000u64);
    let mut image = vec![0u8; root_at as usize * SECTOR + root.len()];
    let entry = |image: &mut [u8], sector: u64, i: usize, kind: u8, start: u64, length: u64| {
        let at = sector as usize * SECTOR + 446 + 16 * i;
        image[at + 4] = kind;
        image[at + 8..at + 12].copy_from_slice(&(start as u32).to_le_bytes());
        image[at + 12..at + 16].copy_from_slice(&(length as u32).to_le_bytes());
        image[sector as usize * SECTOR + 510..sector as usize * SECTOR + 512]
            .copy_from_slice(&[0x55, 0xaa]);
    };
    entry(&mut image, 0, 0, 0x05, 1, 60_000);
    entry(&mut image, 1, 0, 0x83, env_at - 1, 256);
    entry(&mut image, 1, 1, 0x05, 1, 1);
    entry(&mut image, 2, 0, 0x83, root_at - 2, root.len() as u64 / 512);
    let put = |image: &mut [u8], sector: u64, at: usize, bytes: &[u8]| {
        let at = sector as usize * SECTOR + at;
        image[at..at + bytes.len()].copy_from_slice(bytes);
    };
    put(&mut image, SUNXI_TABLE_SECTOR, 8, b"softw411");
    put(&mut image, SUNXI_TABLE_SECTOR, 24, &2u32.to_le_bytes());
    for (i, (name, start)) in [("env", env_at), ("system", root_at)]
        .into_iter()
        .enumerate()
    {
        put(
            &mut image,
            SUNXI_TABLE_SECTOR,
            32 + 128 * i + 4,
            &((start - SUNXI_TABLE_SECTOR) as u32).to_le_bytes(),
        );
        put(
            &mut image,
            SUNXI_TABLE_SECTOR,
            32 + 128 * i + 32,
            name.as_bytes(),
        );
    }
    // U-Boot: 4 KiB long, followed by the script.
    put(&mut image, 38192, 4, b"uboot\0\0\0");
    put(&mut image, 38192, 20, &8192u32.to_le_bytes());
    put(&mut image, 38192, 24, &4096u32.to_le_bytes());
    put(&mut image, 38192 + 8, 0, &1u32.to_le_bytes());
    put(&mut image, 38192 + 8, 4, &100u32.to_le_bytes());
    put(&mut image, 38192 + 8, 16, b"product");
    put(&mut image, env_at, 0, &env);
    put(&mut image, root_at, 0, &root);
    image
}

#[test]
fn an_allwinner_card_boots_with_its_board_script_and_partition_names() {
    let dir = TempDir::new();
    let image = allwinner_image();
    let mut disk = open(&dir, &image);
    let numbers: Vec<_> = partitions(&mut disk)
        .unwrap()
        .iter()
        .map(|p| (p.number, p.start))
        .collect();
    assert_eq!(numbers, [(5, 45_000), (6, 46_000)]);
    let boot = load(&mut disk).unwrap();
    assert_eq!(boot.kernel, kernel());
    assert_eq!(
        boot.command_line,
        "root=/dev/mmcblk0p6 partitions=env@mmcblk0p5:system@mmcblk0p6"
    );
    let Description::Fex(script) = boot.description else {
        panic!("a board script")
    };
    assert_eq!(script.len(), 100);
    assert_eq!(&script[16..23], b"product");
}

#[test]
fn what_is_missing_is_named() {
    let dir = TempDir::new();
    let fails = |image: &[u8]| load(&mut open(&dir, image)).unwrap_err().to_string();
    assert!(fails(&[0; 4096]).contains("partition table"));
    let tree = tree();
    let disk = |env: &[(&str, &str)]| build::disk(env, &tree, 200).unwrap();
    let mut broken = disk(&[("bootcmd", "bootz 40008000")]);
    broken[2048 * SECTOR] ^= 1;
    assert!(fails(&broken).contains("environment"));
    assert!(fails(&disk(&[("x", "1")])).contains("no bootcmd"));
    assert!(fails(&disk(&[("bootcmd", "tftp 1 2")])).contains("\"tftp\""));
    assert!(fails(&disk(&[("bootcmd", "run bootcmd")])).contains("runs itself"));
    assert!(fails(&disk(&[("bootcmd", "bootz 40008000")])).contains("loads no file"));
    assert!(fails(&disk(&[(
        "bootcmd",
        "ext4load mmc 0:2 40008000 /boot/none; bootz 40008000"
    )]))
    .contains("no such file"));
    assert!(fails(&disk(&[(
        "bootcmd",
        "ext4load mmc 0:1 40008000 /boot/zImage; bootz 40008000"
    )]))
    .contains("no ext2"));
    assert!(fails(&disk(&[(
        "bootcmd",
        "ext4load mmc 0:2 40008000 /boot/zImage; bootz 40008000"
    )]))
    .contains("board script"));
}

#[test]
fn boot_parameters_carry_memory_and_the_command_line() {
    let list = atags("root=/dev/mmcblk0p8", 0x4000_0000, 512 << 20);
    let word = |i: usize| u32::from_le_bytes(list[4 * i..4 * i + 4].try_into().unwrap());
    assert_eq!(
        [word(0), word(1), word(5), word(7), word(8)],
        [5, 0x5441_0001, 4, 512 << 20, 0x4000_0000]
    );
    assert_eq!([word(9), word(10)], [7, 0x5441_0009]);
    assert_eq!(&list[44..63], b"root=/dev/mmcblk0p8");
    assert_eq!(list[list.len() - 8..], [0; 8]);
    assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
}

#[test]
fn a_boot_command_that_runs_too_much_is_stopped() {
    let dir = TempDir::new();
    let many = |name: &str| format!("run{}", format!(" {name}").repeat(40));
    let (a, b) = (many("b"), many("c"));
    let env = [
        (
            "bootcmd",
            "run a; ext4load mmc 0:2 40008000 /boot/zImage; bootz 40008000",
        ),
        ("a", &a),
        ("b", &b),
        ("c", ""),
    ];
    let error = load(&mut open(&dir, &build::disk(&env, &tree(), 200).unwrap()))
        .unwrap_err()
        .to_string();
    assert!(error.contains("too many commands"), "{error}");
}

#[test]
fn an_extent_tree_must_get_shallower_at_every_level() {
    let dir = TempDir::new();
    let mut tree = build::Tree::default();
    tree.file("f", 0o644, vec![7; 4096]);
    let mut volume = build::ext4(&tree, 100).unwrap();
    // The file's inode is number 11. Its root index node says depth 1 and
    // points at a node that says depth 1 again, which points at the leaf.
    let inode = 4 * 4096 + 10 * 256 + 40;
    let data = u32::from_le_bytes(volume[inode + 20..inode + 24].try_into().unwrap());
    let node = |volume: &mut [u8], at: usize, depth: u16, child: u32, count: u16| {
        volume[at..at + 8].copy_from_slice(&[0x0a, 0xf3, 1, 0, 4, 0, depth as u8, 0]);
        volume[at + 12..at + 24].fill(0);
        if depth > 0 {
            volume[at + 16..at + 20].copy_from_slice(&child.to_le_bytes());
        } else {
            volume[at + 16..at + 18].copy_from_slice(&count.to_le_bytes());
            volume[at + 20..at + 24].copy_from_slice(&child.to_le_bytes());
        }
    };
    node(&mut volume, inode, 1, 90, 0);
    node(&mut volume, 90 * 4096, 1, 91, 0);
    node(&mut volume, 91 * 4096, 0, data, 1);
    let mut disk = open(&dir, &volume);
    let read = ext4::Ext4::open(&mut disk, 0)
        .unwrap()
        .read_file("f", 1 << 20);
    assert_eq!(
        read.map(|bytes| bytes.len()).map_err(|e| e.to_string()),
        Err("damaged file system".into())
    );
}

#[test]
fn a_kernel_loaded_elsewhere_is_refused() {
    let dir = TempDir::new();
    let env = [(
        "bootcmd",
        "ext4load mmc 0:2 42000000 /boot/zImage; bootz 42000000",
    )];
    let error = load(&mut open(&dir, &build::disk(&env, &tree(), 200).unwrap()))
        .unwrap_err()
        .to_string();
    assert!(error.contains("0x40008000"), "{error}");
}

/// The sectors of `image` that hold something, but for those of the kernel.
fn metadata(image: &[u8], kernel: &[u8]) -> Overlay {
    let of_kernel: std::collections::HashSet<&[u8]> = kernel.chunks(SECTOR).collect();
    let sectors = image.chunks(SECTOR).enumerate();
    let held = sectors.filter(|(_, s)| s.iter().any(|&b| b != 0) && !of_kernel.contains(s));
    Overlay::new(held.map(|(number, s)| (number * SECTOR, s.len())).collect())
}

/// Lay changed metadata over `image` in a file and give it to `read`.
fn changed(name: &str, image: &[u8], kernel: &[u8], read: impl Fn(&mut Disk)) {
    let dir = TempDir::new();
    let path = dir.file("changed.img", image);
    let overlay = metadata(image, kernel);
    Fuzz::new(name)
        .keep_length()
        .inputs(600)
        .memory(64 << 20)
        .run(&[&overlay.taken(image)], |input| {
            let mut disk = Disk::open(&path, true).unwrap();
            overlay.laid(image, input, |at, bytes| {
                disk.write((at / SECTOR) as u64, bytes).unwrap()
            });
            read(&mut disk);
        });
}

fn small_tree() -> build::Tree {
    let mut tree = build::Tree::default();
    tree.file("boot/zImage-1", 0o644, vec![0xaa; 9000])
        .link("boot/zImage", "zImage-1")
        .directory("dev");
    tree
}

#[test]
fn a_changed_image_is_refused_or_read() {
    let env = [(
        "bootcmd",
        "ext4load mmc 0:2 40008000 /boot/zImage; bootz 40008000 - 43000000",
    )];
    let image = build::disk(&env, &small_tree(), 100).unwrap();
    changed("flash image", &image, &[0xaa; 9000], |disk| {
        let _ = load(disk);
        let _ = ext4::Ext4::open(disk, 2048 + 256)
            .and_then(|mut fs| fs.read_file("boot/zImage", 1 << 20));
    });
}

#[test]
fn a_changed_allwinner_card_is_refused_or_read() {
    let image = allwinner_image();
    changed("Allwinner image", &image, &kernel(), |disk| {
        let _ = partitions(disk);
        let _ = load(disk);
    });
}

#[test]
fn a_changed_device_tree_takes_a_command_line_or_is_refused() {
    let dtb = device_tree();
    Fuzz::new("device tree").run(&[&dtb], |input| {
        let _ = set_command_line(input, "console=ttyS0");
    });
}
