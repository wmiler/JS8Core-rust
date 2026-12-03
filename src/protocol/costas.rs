//! Port of: `include/js8core/protocol/costas.hpp` + `src/protocol/costas.cpp`
//! Costas synchronization arrays used for time and frequency acquisition in JS8 frames.

/// Costas tone sequence variant selected by JS8 submode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CostasType {
    /// Original JS8 Costas sequence used by Normal (`SubmodeId::A`).
    Original,
    /// Modified JS8 Costas sequence used by Fast (`B`), Turbo (`C`), Slow (`E`), and Ultra (`I`).
    Modified,
}

/// One 7-tone Costas synchronization sequence.
pub type CostasRow = [u8; 7];

/// 3 Costas sync arrays (start, middle, end), each 7 tones wide.
pub type CostasArray = [CostasRow; 3];

const fn row(a: u8, b: u8, c: u8, d: u8, e: u8, f: u8, g: u8) -> CostasRow {
    [a, b, c, d, e, f, g]
}

const COSTAS_ORIG_ROW: CostasRow = row(4, 2, 5, 6, 1, 3, 0);

const COSTAS_ORIGINAL: CostasArray = [COSTAS_ORIG_ROW, COSTAS_ORIG_ROW, COSTAS_ORIG_ROW];

const COSTAS_MODIFIED: CostasArray = [
    row(0, 6, 2, 3, 5, 4, 1),
    row(1, 5, 0, 2, 3, 6, 4),
    row(2, 5, 0, 6, 4, 1, 3),
];

/// Returns a static reference to the requested 3x7 Costas synchronization array.
pub const fn costas(costas_type: CostasType) -> &'static CostasArray {
    match costas_type {
        CostasType::Original => &COSTAS_ORIGINAL,
        CostasType::Modified => &COSTAS_MODIFIED,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn costas_arrays_match_canonical_values() {
        let orig = costas(CostasType::Original);
        assert_eq!(orig.first(), Some(&row(4, 2, 5, 6, 1, 3, 0)));
        assert_eq!(orig.get(1), Some(&row(4, 2, 5, 6, 1, 3, 0)));
        assert_eq!(orig.get(2), Some(&row(4, 2, 5, 6, 1, 3, 0)));

        let modified = costas(CostasType::Modified);
        assert_eq!(modified.first(), Some(&row(0, 6, 2, 3, 5, 4, 1)));
        assert_eq!(modified.get(1), Some(&row(1, 5, 0, 2, 3, 6, 4)));
        assert_eq!(modified.get(2), Some(&row(2, 5, 0, 6, 4, 1, 3)));
    }

    #[test]
    fn each_costas_row_is_valid_permutation() {
        for kind in [CostasType::Original, CostasType::Modified] {
            for r in costas(kind) {
                let mut sorted = *r;
                sorted.sort_unstable();
                assert_eq!(sorted, row(0, 1, 2, 3, 4, 5, 6));
            }
        }
    }
}
