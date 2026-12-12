//! PKWare DCL "implode" decompression (the codec of the body streams of the oldest part files).
//!
//! The oldest saves (Parasolid transmit version 13, schema `SCH_<modeller>_13006` with no embedded schema) have no
//! partition: each configuration's bodies are one part transmit in the stream `Contents/Config-<id>-Body`, stored as a
//! little-endian u32 length and then that many bytes of imploded data (see [`body_stream`]).
//!
//! The format, as zlib's `contrib/blast` documents it: byte 0 says whether literals are Huffman coded (1) or plain
//! bytes (0), byte 1 is the dictionary size code (4, 5 or 6: a 1, 2 or 4 KiB window). Then bits are taken from each
//! byte starting at its low bit: a 0 bit and a literal, or a 1 bit and a copy (a length code and its extra bits, then
//! a distance code and its low bits; the length 519 ends the data). The three Huffman codes are fixed; their code
//! lengths are given below run-length packed (low nibble the length, high nibble the repeat count less one), and
//! every code bit is stored inverted, most significant bit first.
//!
//! The format facts (and the fact that these streams use it) are from the Mitcad project's notes (MIT; see
//! THIRD_PARTY.md) and zlib `contrib/blast`; the code is our own. Every read is bounds checked and the output is limited.

use crate::error::{SldprtError, R};

const MAX_BITS: usize = 13;

/// Code lengths of the 256 literals (run-length packed).
const LITERAL_LENGTHS: [u8; 98] = [
    11, 124, 8, 7, 28, 7, 188, 13, 76, 4, 10, 8, 12, 10, 12, 10, 8, 23, 8, 9, 7, 6, 7, 8, 7, 6, 55, 8, 23, 24, 12, 11, 7, 9, 11, 12, 6, 7, 22, 5, 7, 24, 6, 11, 9, 6, 7, 22, 7, 11, 38, 7, 9, 8, 25, 11, 8,
    11, 9, 12, 8, 12, 5, 38, 5, 38, 5, 11, 7, 5, 6, 21, 6, 10, 53, 8, 7, 24, 10, 27, 44, 253, 253, 253, 252, 252, 252, 13, 12, 45, 12, 45, 12, 61, 12, 45, 44, 173,
];
/// Code lengths of the 16 length symbols.
const LENGTH_LENGTHS: [u8; 6] = [2, 35, 36, 53, 38, 23];
/// Code lengths of the 64 distance symbols.
const DISTANCE_LENGTHS: [u8; 7] = [2, 20, 53, 230, 247, 151, 248];
/// Base copy length of each length symbol, and its count of extra bits.
pub(crate) const LENGTH_BASE: [usize; 16] = [3, 2, 4, 5, 6, 7, 8, 9, 10, 12, 16, 24, 40, 72, 136, 264];
pub(crate) const LENGTH_EXTRA: [u32; 16] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8];
/// The copy length that ends the data.
pub(crate) const END: usize = 519;

fn corrupt(msg: impl Into<String>) -> SldprtError {
    SldprtError::new("inflate.implode", msg)
}

/// The code length of every symbol of a packed table.
pub(crate) fn unpack(packed: &[u8]) -> Vec<u8> {
    let mut out = vec![];
    for &b in packed {
        for _ in 0..=(b >> 4) {
            out.push(b & 15);
        }
    }
    out
}

pub(crate) fn literal_lengths() -> Vec<u8> {
    unpack(&LITERAL_LENGTHS)
}
pub(crate) fn length_lengths() -> Vec<u8> {
    unpack(&LENGTH_LENGTHS)
}
pub(crate) fn distance_lengths() -> Vec<u8> {
    unpack(&DISTANCE_LENGTHS)
}

/// A canonical Huffman code: the number of codes of each length and the symbols in code order.
struct Code {
    count: [u16; MAX_BITS + 1],
    symbol: Vec<u16>,
}

impl Code {
    fn new(lengths: &[u8]) -> Code {
        let mut count = [0u16; MAX_BITS + 1];
        for &n in lengths {
            count[n as usize] += 1;
        }
        let mut offs = [0usize; MAX_BITS + 1];
        for n in 1..MAX_BITS {
            offs[n + 1] = offs[n] + count[n] as usize;
        }
        let mut symbol = vec![0u16; lengths.len()];
        for (s, &n) in lengths.iter().enumerate() {
            if n != 0 {
                symbol[offs[n as usize]] = s as u16;
                offs[n as usize] += 1;
            }
        }
        Code { count, symbol }
    }
}

struct Bits<'a> {
    data: &'a [u8],
    at: usize,
    buf: u32,
    held: u32,
}

impl Bits<'_> {
    /// `need` (at most 16) bits, the first taken from the low end of the current byte.
    fn bits(&mut self, need: u32) -> R<u32> {
        let mut v = self.buf;
        while self.held < need {
            let b = *self.data.get(self.at).ok_or_else(|| corrupt(format!("the imploded data ends before its end code (after {} bytes)", self.data.len())))?;
            v |= (b as u32) << self.held;
            self.at += 1;
            self.held += 8;
        }
        self.buf = v >> need;
        self.held -= need;
        Ok(v & ((1u32 << need) - 1))
    }

    fn decode(&mut self, code: &Code) -> R<usize> {
        let (mut v, mut first, mut index) = (0usize, 0usize, 0usize);
        for n in 1..=MAX_BITS {
            v |= (self.bits(1)? ^ 1) as usize;
            let count = code.count[n] as usize;
            if v < first + count {
                return Ok(code.symbol[index + v - first] as usize);
            }
            index += count;
            first = (first + count) << 1;
            v <<= 1;
        }
        Err(corrupt(format!("an invalid Huffman code at byte {}", self.at)))
    }
}

/// The data imploded in `data`, decompressed; at most `max_out` bytes (`limit.inflate` past that). Errors are
/// `inflate.implode` for data that is not imploded or is damaged.
pub fn explode(data: &[u8], max_out: usize) -> R<Vec<u8>> {
    let mut input = Bits { data, at: 0, buf: 0, held: 0 };
    let coded = input.bits(8)?;
    let dict = input.bits(8)?;
    if coded > 1 {
        return Err(corrupt(format!("not imploded data (literal mode byte {coded})")));
    }
    if !(4..=6).contains(&dict) {
        return Err(corrupt(format!("not imploded data (dictionary size code {dict})")));
    }
    let literals = Code::new(&literal_lengths());
    let lengths = Code::new(&length_lengths());
    let distances = Code::new(&distance_lengths());
    let mut out: Vec<u8> = Vec::with_capacity(data.len().saturating_mul(3).min(max_out));
    loop {
        if input.bits(1)? == 1 {
            let sym = input.decode(&lengths)?;
            let len = LENGTH_BASE[sym] + input.bits(LENGTH_EXTRA[sym])? as usize;
            if len == END {
                return Ok(out);
            }
            let low = if len == 2 { 2 } else { dict };
            let dist = (input.decode(&distances)? << low) + input.bits(low)? as usize + 1;
            if dist > out.len() {
                return Err(corrupt(format!("a copy from {dist} bytes back with only {} bytes written", out.len())));
            }
            if out.len() + len > max_out {
                return Err(SldprtError::new("limit.inflate", "imploded data exceeds the size limit"));
            }
            let from = out.len() - dist;
            for k in 0..len {
                let b = out[from + k];
                out.push(b);
            }
        } else {
            let b = if coded == 1 { input.decode(&literals)? as u8 } else { input.bits(8)? as u8 };
            if out.len() >= max_out {
                return Err(SldprtError::new("limit.inflate", "imploded data exceeds the size limit"));
            }
            out.push(b);
        }
    }
}

/// The Parasolid transmit of a body stream (`Contents/Config-<id>-Body`): a little-endian u32 length, then that many
/// bytes of imploded data, which must decompress to a neutral binary transmit (`PS 00 00`).
pub fn body_stream(stream: &[u8], max_out: usize) -> R<Vec<u8>> {
    let len = stream.get(..4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize).ok_or_else(|| corrupt("a body stream shorter than its length word"))?;
    let data = stream.get(4..4usize.saturating_add(len)).ok_or_else(|| corrupt(format!("a body stream cut short: {len} bytes announced, {} present", stream.len() - 4)))?;
    let t = explode(data, max_out)?;
    if !t.starts_with(b"PS\0\0") {
        return Err(corrupt("a body stream that holds no neutral binary transmit"));
    }
    Ok(t)
}

/// Whether `name` is a body stream (`.../Config-<id>-Body`, not `...-Bodies`).
pub fn is_body_stream(name: &str) -> bool {
    let last = name.rsplit('/').next().unwrap_or(name);
    last.strip_prefix("Config-").and_then(|r| r.strip_suffix("-Body")).map_or(false, |n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// A small imploder, for tests only: greedy matching, coded or plain literals.
#[cfg(test)]
pub(crate) mod encode {
    use super::*;

    pub struct BitW {
        pub out: Vec<u8>,
        acc: u32,
        n: u32,
    }
    impl BitW {
        pub fn new() -> BitW {
            BitW { out: vec![], acc: 0, n: 0 }
        }
        /// `count` bits of `v`, low bit first.
        pub fn put(&mut self, v: u32, count: u32) {
            for i in 0..count {
                self.acc |= ((v >> i) & 1) << self.n;
                self.n += 1;
                if self.n == 8 {
                    self.out.push(self.acc as u8);
                    self.acc = 0;
                    self.n = 0;
                }
            }
        }
        pub fn finish(mut self) -> Vec<u8> {
            if self.n > 0 {
                self.out.push(self.acc as u8);
            }
            self.out
        }
    }

    /// Canonical codes (value, length) of each symbol, in the decoder's order.
    pub fn codes(lengths: &[u8]) -> Vec<(u32, u32)> {
        let mut out = vec![(0u32, 0u32); lengths.len()];
        let mut code = 0u32;
        for n in 1..=MAX_BITS as u32 {
            for (s, &l) in lengths.iter().enumerate() {
                if l as u32 == n {
                    out[s] = (code, n);
                    code += 1;
                }
            }
            code <<= 1;
        }
        out
    }

    /// Write a Huffman code: most significant bit first, every bit inverted.
    pub fn put_code(w: &mut BitW, (c, n): (u32, u32)) {
        for i in (0..n).rev() {
            w.put(((c >> i) & 1) ^ 1, 1);
        }
    }

    pub fn put_length(w: &mut BitW, lc: &[(u32, u32)], len: usize) {
        let s = (0..16).find(|&s| len >= LENGTH_BASE[s] && len < LENGTH_BASE[s] + (1 << LENGTH_EXTRA[s])).unwrap();
        w.put(1, 1);
        put_code(w, lc[s]);
        w.put((len - LENGTH_BASE[s]) as u32, LENGTH_EXTRA[s]);
    }

    pub fn implode(data: &[u8], coded: bool, dict: u32) -> Vec<u8> {
        let (lit, lc, dc) = (codes(&literal_lengths()), codes(&length_lengths()), codes(&distance_lengths()));
        let mut w = BitW::new();
        w.put(coded as u32, 8);
        w.put(dict, 8);
        let mut i = 0;
        while i < data.len() {
            // longest match within reach (length 2 only from at most 256 back)
            let (mut best, mut bd) = (0usize, 0usize);
            for d in 1..=i.min(64 << dict) {
                let mut l = 0;
                while l < 518 && i + l < data.len() && data[i + l - d] == data[i + l] {
                    l += 1;
                }
                if l > best && !(l == 2 && d > 256) {
                    best = l;
                    bd = d;
                }
            }
            if best >= 2 {
                put_length(&mut w, &lc, best);
                let low = if best == 2 { 2 } else { dict };
                put_code(&mut w, dc[(bd - 1) >> low]);
                w.put(((bd - 1) & ((1 << low) - 1)) as u32, low);
                i += best;
            } else {
                w.put(0, 1);
                if coded {
                    put_code(&mut w, lit[data[i] as usize]);
                } else {
                    w.put(data[i] as u32, 8);
                }
                i += 1;
            }
        }
        put_length(&mut w, &lc, END);
        w.finish()
    }
}

#[cfg(test)]
mod tests {
    use super::encode::implode;
    use super::*;

    #[test]
    fn the_blast_example_explodes() {
        // zlib contrib/blast's example: plain literals, 1 KiB window, "AI" then a copy of 11 bytes from 2 back
        assert_eq!(explode(&[0x00, 0x04, 0x82, 0x24, 0x25, 0x8f, 0x80, 0x7f], 1 << 20).unwrap(), b"AIAIAIAIAIAIA");
    }

    #[test]
    fn the_code_tables_are_complete() {
        // each fixed code fills its code space exactly (Kraft sum 1), so no bit string is left undecodable short of 13
        for (lens, n) in [(literal_lengths(), 256), (length_lengths(), 16), (distance_lengths(), 64)] {
            assert_eq!(lens.len(), n);
            let kraft: f64 = lens.iter().map(|&l| 0.5f64.powi(l as i32)).sum();
            assert!((kraft - 1.0).abs() < 1e-12, "{kraft}");
        }
    }

    #[test]
    fn round_trips_in_every_mode() {
        let mut text: Vec<u8> = b"PS\0\0: TRANSMIT FILE created by modeller version 1300135 SCH_1300135_13006 ".to_vec();
        for k in 0..600u32 {
            text.extend_from_slice(&k.to_be_bytes());
            text.extend_from_slice(&[0, 0x1f, (k % 7) as u8, 0x3f, 0xf0]);
        }
        text.extend(std::iter::repeat(b'x').take(2000)); // long runs: lengths up to 518
        text.extend((0..=255u8).cycle().take(1500)); // every literal
        for coded in [false, true] {
            for dict in 4..=6 {
                let z = implode(&text, coded, dict);
                assert!(z.len() < text.len(), "coded {coded} dict {dict}: {} -> {}", text.len(), z.len());
                assert_eq!(explode(&z, 1 << 20).unwrap(), text, "coded {coded} dict {dict}");
            }
        }
        // empty data: just the end code
        assert_eq!(explode(&implode(b"", true, 6), 10).unwrap(), b"");
    }

    #[test]
    fn damage_is_an_error_never_a_panic() {
        let text: Vec<u8> = (0..3000u32).flat_map(|k| (k % 251).to_le_bytes()).collect();
        let z = implode(&text, true, 5);
        // not imploded data at all
        assert_eq!(explode(&[0x78, 0x9c, 1, 2], 1 << 20).unwrap_err().code, "inflate.implode");
        assert_eq!(explode(&[0x00, 0x07, 0, 0], 1 << 20).unwrap_err().code, "inflate.implode");
        assert_eq!(explode(&[0x00], 1 << 20).unwrap_err().code, "inflate.implode");
        assert_eq!(explode(&[], 1 << 20).unwrap_err().code, "inflate.implode");
        // a copy from before the start
        assert_eq!(explode(&[0x00, 0x04, 0xff, 0xff], 1 << 20).unwrap_err().code, "inflate.implode");
        // cut short anywhere: an error
        for cut in 0..z.len() - 1 {
            let e = explode(&z[..cut], 1 << 20).unwrap_err();
            assert_eq!(e.code, "inflate.implode", "cut at {cut}");
        }
        // every byte flipped in turn: an error or some output, never a panic, and never more than the limit
        for k in 0..z.len() {
            for mask in [0x01u8, 0x80, 0xff] {
                let mut d = z.clone();
                d[k] ^= mask;
                if let Ok(o) = explode(&d, 20_000) {
                    assert!(o.len() <= 20_000);
                }
            }
        }
        // the output limit
        assert_eq!(explode(&z, 100).unwrap_err().code, "limit.inflate");
        assert_eq!(explode(&z, text.len()).unwrap(), text);
    }

    #[test]
    fn a_body_stream_is_a_length_and_an_imploded_transmit() {
        let t = b"PS\0\0 a transmit".to_vec();
        let z = implode(&t, false, 4);
        let mut s = (z.len() as u32).to_le_bytes().to_vec();
        s.extend_from_slice(&z);
        s.extend_from_slice(&[9, 9, 9]); // bytes after the announced length are not read
        assert_eq!(body_stream(&s, 1 << 20).unwrap(), t);
        assert_eq!(body_stream(&s[..3], 1 << 20).unwrap_err().code, "inflate.implode");
        assert_eq!(body_stream(&s[..s.len() - 5], 1 << 20).unwrap_err().code, "inflate.implode");
        // a stream holding something else than a transmit
        let z = implode(b"not a transmit", true, 6);
        let mut s = (z.len() as u32).to_le_bytes().to_vec();
        s.extend_from_slice(&z);
        assert_eq!(body_stream(&s, 1 << 20).unwrap_err().code, "inflate.implode");
        let mut s = 4u32.to_le_bytes().to_vec();
        s.extend_from_slice(&[0x78, 0x9c, 1, 2]);
        assert_eq!(body_stream(&s, 1 << 20).unwrap_err().code, "inflate.implode");
        assert!(is_body_stream("Contents/Config-0-Body") && is_body_stream("Config-12-Body"));
        assert!(!is_body_stream("Contents/Config-0-Bodies") && !is_body_stream("Contents/Config--Body") && !is_body_stream("Config-0-FeatureBodies/x-Body"));
    }

    fn body_stream_of(transmit: &[u8]) -> Vec<u8> {
        let z = implode(transmit, true, 6);
        let mut s = (z.len() as u32).to_le_bytes().to_vec();
        s.extend_from_slice(&z);
        s
    }

    fn old_save(streams: Vec<(&str, Vec<u8>)>) -> crate::container::Container {
        use crate::container::{Container, Kind, Stream};
        Container { kind: Kind::Ole2, streams: streams.into_iter().map(|(n, d)| Stream { name: n.into(), data: d, crc_ok: true }).collect(), skipped_hits: 0, warnings: vec![], damaged: vec![] }
    }

    #[test]
    fn an_old_save_is_read_from_its_imploded_body_stream() {
        // the 10 mm cube of the fixtures, written again as a version-13 transmit (base schema, nothing embedded, the BODY
        // without its later fields) and imploded into a body stream, the only geometry of the file
        let lim = crate::Limits::default();
        let bytes = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/sw2022_cube_10mm.sldprt")).unwrap();
        let c = crate::container::open(&bytes, &lim).unwrap();
        let t = c.transmits(&lim).unwrap().into_iter().find(|t| t.kind == crate::container::TransmitKind::Partition && !t.stream.contains("Ghost")).unwrap();
        let (v13, n) = crate::xt::write13::transmit(&crate::xt::read_xt(&t.data, &lim).unwrap());
        assert!(n > 50, "{n} nodes");
        let back = crate::xt::read_xt(&v13, &lim).unwrap();
        assert_eq!((back.nodes.len(), back.embedded, back.trailing_bytes), (n, false, 0));
        let old = old_save(vec![("Contents/Config-0-Body", body_stream_of(&v13)), ("Contents/Config-0-Bodies", vec![1, 2, 3])]);
        let ts = old.transmits(&lim).unwrap();
        assert_eq!(ts.len(), 1);
        assert_eq!((ts[0].stream.as_str(), ts[0].kind, ts[0].data == v13), ("Contents/Config-0-Body", crate::container::TransmitKind::Partition, true));
        let r = crate::import_container(&old, &lim).unwrap();
        assert_eq!((r.solids, r.stream.as_str(), r.schema.as_str()), (1, "Contents/Config-0-Body", "SCH_1300135_13006"));
        assert_eq!(r.parasolid_version().unwrap().0, 1300135);
        let vol = ck_topo::mass::mass_props(&r.body).volume;
        assert!((vol - 1000.0).abs() < 1e-6, "{vol}");
        assert_eq!(r.body.num_faces(), 6);
        // a damaged body stream: the error names it, never "no transmit" with no reason
        let mut bad = body_stream_of(&v13);
        bad[4] = 7; // the literal mode byte
        let e = crate::import_container(&old_save(vec![("Contents/Config-0-Body", bad)]), &lim).unwrap_err();
        assert_eq!(e.code, "container.corrupt");
        assert!(e.message.contains("Config-0-Body") && e.message.contains("inflate.implode"), "{}", e.message);
        // the stream limit holds for an imploded transmit too
        let small = crate::Limits { max_stream: 1000, ..crate::Limits::default() };
        assert_eq!(old.transmits(&small).unwrap_err().code, "limit.inflate");
    }
}
