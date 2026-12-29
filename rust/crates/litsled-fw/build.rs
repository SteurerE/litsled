//! Link avr-libc's tuned assembly soft-float routines as strong definitions.
//!
//! Rust's `compiler_builtins` provides the float helpers as weak symbols with
//! a very slow generic implementation (~78 Hz IMU loop on the ATmega328P).
//! avr-libc's `libm.a` contains hand-optimised assembly versions of the same
//! symbols. Extracting the relevant objects and passing them directly to the
//! linker makes their strong definitions win (result: ~350 Hz loop).

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

/// IEEE-754 single-precision helper objects from avr-libc's libm.a.
const FLOAT_OBJECTS: &[&str] = &[
    "addsf3.o",
    "addsf3x.o",
    "mulsf3.o",
    "mulsf3x.o",
    "divsf3.o",
    "divsf3x.o",
    "cmpsf2.o",
    "gesf2.o",
    "unordsf2.o",
    "negsf2.o",
    "fixsfsi.o",
    "fixunssfsi.o",
    "floatsisf.o",
    "fp_round.o",
    "fp_inf.o",
    "fp_nan.o",
    "fp_pscA.o",
    "fp_pscB.o",
    "fp_split3.o",
    "fp_zero.o",
    "fp_cmp.o",
    "fp_mpack.o",
];

fn main() {
    println!("cargo:rerun-if-changed=build.rs");

    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() != Ok("avr") {
        return;
    }

    let avr_gcc = env::var("AVR_GCC").unwrap_or_else(|_| "avr-gcc".to_string());
    let avr_ar = env::var("AVR_AR").unwrap_or_else(|_| "avr-ar".to_string());

    let libm_output = Command::new(&avr_gcc)
        .args(["-mmcu=atmega328p", "-print-file-name=libm.a"])
        .output()
        .expect("failed to run avr-gcc; install avr-gcc (e.g. brew install osx-cross/avr/avr-gcc@9)");
    assert!(
        libm_output.status.success(),
        "avr-gcc -print-file-name=libm.a failed"
    );
    let libm_path = String::from_utf8(libm_output.stdout)
        .expect("non-utf8 avr-gcc output")
        .trim()
        .to_string();
    println!("cargo:rerun-if-changed={libm_path}");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let float_dir = out_dir.join("avr-libm-float");
    fs::create_dir_all(&float_dir).expect("create avr-libm-float dir");

    for obj in FLOAT_OBJECTS {
        let status = Command::new(&avr_ar)
            .arg("x")
            .arg(&libm_path)
            .arg(obj)
            .current_dir(&float_dir)
            .status()
            .expect("failed to run avr-ar");
        assert!(
            status.success(),
            "failed to extract {obj} from {libm_path} (unexpected avr-libc layout?)"
        );
        println!("cargo:rustc-link-arg={}", float_dir.join(obj).display());
    }
}
