// SPDX-License-Identifier: MIT
//! The host tool of embassy/script/build.sh:
//!
//!   elf2uf2 INPUT.elf OUTPUT.uf2   the UF2 the RP2040 boot ROM takes
//!   elf2uf2 --size INPUT.elf       text, data and bss, as arm-none-eabi-size

use std::process::ExitCode;

const USAGE: &str = "usage: elf2uf2 INPUT.elf OUTPUT.uf2\n       elf2uf2 --size INPUT.elf";

fn read(path: &str) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{path}: {e}"))
}

fn convert(input: &str, output: &str) -> Result<(), String> {
    let uf2 = elf2uf2::elf_to_uf2(&read(input)?).map_err(|e| format!("{input}: {e}"))?;
    std::fs::write(output, uf2).map_err(|e| format!("{output}: {e}"))
}

fn print_size(input: &str) -> Result<(), String> {
    let s = elf2uf2::size(&read(input)?).map_err(|e| format!("{input}: {e}"))?;
    let dec = s.text + s.data + s.bss;
    println!(
        "{:>7}\t{:>7}\t{:>7}\t{:>7}\t{:>7}\tfilename",
        "text", "data", "bss", "dec", "hex"
    );
    println!(
        "{:>7}\t{:>7}\t{:>7}\t{:>7}\t{:>7x}\t{input}",
        s.text, s.data, s.bss, dec, dec
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.as_slice() {
        [flag, input] if flag == "--size" => print_size(input),
        [input, output] if !input.starts_with('-') => convert(input, output),
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("elf2uf2: {e}");
            ExitCode::FAILURE
        }
    }
}
