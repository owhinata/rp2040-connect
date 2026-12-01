// SPDX-License-Identifier: MIT
//! The host tool of embassy/script/build.sh:
//!
//!   ram-check ELF RAM_LIST HOT_PATH
//!
//! prints what the checks found and exits with status 1 when the image
//! violates one (the violations on standard error);
//!
//!   ram-check --verbose ELF RAM_LIST HOT_PATH
//!
//! also lists the functions of the hot path and those in RAM off it;
//!
//!   ram-check --list ELF
//!
//! prints the functions: address, size, own stack frame, indirect calls,
//! calls into the flash from RAM, and a readable name.

use std::process::ExitCode;

const USAGE: &str = "usage: ram-check [--verbose] ELF RAM_LIST(ram_code.x) HOT_PATH(hot_path.txt)\n       ram-check --list ELF";

fn read(path: &str) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{path}: {e}"))
}

fn text(path: &str) -> Result<String, String> {
    std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))
}

fn run(elf: &str, ram_list: &str, hot_path: &str, verbose: bool) -> Result<bool, String> {
    let image = ram_check::elf::Elf::parse(read(elf)?).map_err(|e| format!("{elf}: {e}"))?;
    let patterns = ram_check::config::ram_patterns(&text(ram_list)?)
        .map_err(|e| format!("{ram_list}: {e}"))?;
    let hot =
        ram_check::config::hot_path(&text(hot_path)?).map_err(|e| format!("{hot_path}: {e}"))?;
    let report = ram_check::check::run(&ram_check::check::Inputs {
        elf: &image,
        ram_list: &patterns,
        hot: &hot,
        boot2: &rp2040_boot2::BOOT_LOADER_W25Q080,
        verbose,
    })
    .map_err(|e| format!("{elf}: {e}"))?;
    print!("{}", report.text);
    for e in &report.errors {
        eprintln!("ram-check: {e}");
    }
    Ok(report.errors.is_empty())
}

fn list(elf: &str) -> Result<bool, String> {
    let image = ram_check::elf::Elf::parse(read(elf)?).map_err(|e| format!("{elf}: {e}"))?;
    let img = ram_check::image::load(&image).map_err(|e| format!("{elf}: {e}"))?;
    println!("address   size  frame indirect name");
    for f in &img.functions {
        let frame = f.frame.map_or("?".to_string(), |v| v.to_string());
        println!(
            "{:08x} {:5} {:>6} {:8} {}",
            f.addr,
            f.size,
            frame,
            f.indirect_calls,
            ram_check::names::readable(f.name())
        );
        if let Some(why) = &f.frame_error {
            println!("{:30}the frame is not known: {why}", "");
        }
    }
    Ok(true)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.as_slice() {
        [flag, elf] if flag == "--list" => list(elf),
        [elf, ram_list, hot_path] if !elf.starts_with('-') => run(elf, ram_list, hot_path, false),
        [flag, elf, ram_list, hot_path] if flag == "--verbose" => {
            run(elf, ram_list, hot_path, true)
        }
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("ram-check: {e}");
            ExitCode::FAILURE
        }
    }
}
