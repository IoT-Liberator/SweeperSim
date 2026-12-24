// Test firmware, built by the bench tests with `rustc --cfg kind="..."`.
// Every variant drives forward; the faulty ones fail after 500 ms.
use std::ffi::c_void;

#[repr(C)]
pub struct Actuation {
    abi: u32,
    size: u32,
    flags: u32,
    reserved: u32,
    duty: [f64; 2],
    linear: f64,
    angular: f64,
}

struct Context {
    role: u32,
    x: f64,
}

#[no_mangle]
pub extern "C" fn s50_sil_v1_create(_abi: u32, role: u32) -> *mut c_void {
    if cfg!(kind = "nocreate") {
        return std::ptr::null_mut();
    }
    Box::into_raw(Box::new(Context { role, x: 0.0 })).cast()
}

/// # Safety
/// Pointers are the host's, valid for the call.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(ctx: *mut c_void, sensors: *const u8, request: *const Actuation, result: *mut Actuation) -> i32 {
    let ctx = &mut *ctx.cast::<Context>();
    let tick = *sensors.add(8).cast::<u64>();
    let ms = tick / 72_000;
    let result = &mut *result;
    if ctx.role == 2 {
        let speed = 0.5 * (*sensors.add(40).cast::<f64>() + *sensors.add(48).cast::<f64>());
        ctx.x += speed * 0.001;
        if ms == 0 {
            eprintln!("@phase forward");
            // A 4 x 2 map: one occupied cell, three free.
            eprintln!("@map 4 2 0.1 0 -0.1 ...#????");
            if cfg!(kind = "mapper") {
                // The walls of a 3 x 1 m room seen from (0.5, 0.5), as a
                // map 0.1 m right and 0.05 m up of where they are.
                let cells: String = (0..20)
                    .flat_map(|y| (0..60).map(move |x| if x == 0 || y == 0 || x == 59 || y == 19 { '#' } else { '.' }))
                    .collect();
                eprintln!("@map 60 20 0.05 -0.4 -0.45 {cells}");
                eprintln!("@phase mapped");
            }
        }
        if ms % 100 == 0 {
            eprintln!("@pose {:.4} 0 0", ctx.x);
        }
        result.flags = 2;
        result.linear = 0.2;
    } else {
        result.flags = 1;
        let _ = request;
        // "strong" has the torque to pass floor strips.
        result.duty = if cfg!(kind = "strong") { [0.7, 0.7] } else { [0.4, 0.4] };
    }
    if ms >= 500 && ctx.role == 1 {
        if cfg!(kind = "crash") {
            eprintln!("about to touch address zero");
            std::ptr::write_volatile(std::hint::black_box(8 as *mut u32), 1);
        }
        if cfg!(kind = "panic") {
            panic!("planned panic in the firmware");
        }
        if cfg!(kind = "hang") {
            println!("stdout must not break the protocol");
            loop {
                std::hint::spin_loop();
            }
        }
        if cfg!(kind = "garbage") {
            result.duty = [f64::NAN, 7.0];
        }
        if cfg!(kind = "status") {
            return 9;
        }
    }
    0
}

/// # Safety
/// `ctx` came from create.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    drop(Box::from_raw(ctx.cast::<Context>()));
}
