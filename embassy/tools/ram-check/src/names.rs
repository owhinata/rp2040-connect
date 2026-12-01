// SPDX-License-Identifier: MIT
//! Names: the linker's wildcard patterns and a readable form of Rust's v0
//! symbol names for the messages.

/// Whether `text` matches the linker script wildcard `pattern`: `*` is
/// any run of characters, `?` any one character (the subset of the
/// linker's wildcards that the lists use).
pub fn glob_match(pattern: &str, text: &str) -> bool {
    let p = pattern.as_bytes();
    let t = text.as_bytes();
    let (mut pi, mut ti) = (0, 0);
    let mut star: Option<(usize, usize)> = None;
    while ti < t.len() {
        if pi < p.len() && (p[pi] == b'?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == b'*' {
            star = Some((pi, ti));
            pi += 1;
        } else if let Some((sp, st)) = star {
            pi = sp + 1;
            ti = st + 1;
            star = Some((sp, st + 1));
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == b'*' {
        pi += 1;
    }
    pi == p.len()
}

/// Whether the pattern uses only the wildcards [`glob_match`] knows.
pub fn glob_supported(pattern: &str) -> bool {
    !pattern.contains(['[', ']', '\\', '{', '}'])
}

/// A readable form of a v0-mangled Rust symbol (`_R...`): its identifiers
/// joined with `::`, without the crates' hashes and the type structure
/// (`<...>` of generics are lost). Other names are returned as they are.
pub fn readable(name: &str) -> String {
    let Some(rest) = name.strip_prefix("_R") else {
        return name.to_string();
    };
    let b = rest.as_bytes();
    let mut parts: Vec<String> = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        // A disambiguator or crate root hash ("s<base62>_", "Cs<base62>_"),
        // a back-reference ("B<base62>_").
        if (c == b's' || c == b'B')
            && i + 1 < b.len()
            && (b[i + 1].is_ascii_alphanumeric() || b[i + 1] == b'_')
        {
            let mut j = i + 1;
            while j < b.len() && b[j].is_ascii_alphanumeric() {
                j += 1;
            }
            if j < b.len() && b[j] == b'_' {
                i = j + 1;
                continue;
            }
        }
        if c.is_ascii_digit() && c != b'0' {
            let mut j = i;
            let mut len = 0usize;
            while j < b.len() && b[j].is_ascii_digit() {
                len = len * 10 + (b[j] - b'0') as usize;
                j += 1;
            }
            // "_" separates a length from an identifier that starts with a
            // digit or "_".
            if j < b.len() && b[j] == b'_' {
                j += 1;
            }
            if j + len <= b.len() && len > 0 {
                parts.push(String::from_utf8_lossy(&b[j..j + len]).into_owned());
                i = j + len;
                continue;
            }
        }
        i += 1;
    }
    if parts.is_empty() {
        name.to_string()
    } else {
        parts.join("::")
    }
}
