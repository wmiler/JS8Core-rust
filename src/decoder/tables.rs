//! Port of: `src/decoder/decoder_tables.hpp`

use std::f32::consts::TAU as F32_TAU;

use crate::protocol::costas::CostasType;

// Code and frame geometry.
pub const CODE_LENGTH: usize = 174; // coded bits
pub const PAYLOAD_BITS: usize = 87; // message plus CRC
pub const PARITY_BITS: usize = 87; // check equations
pub const DATA_SYMBOLS: usize = 58; // data tones per frame
pub const SYNC_SYMBOLS: usize = 21; // three Costas blocks
pub const CHANNEL_SYMBOLS: usize = 79; // sync + data
pub const FRAME_CHARACTERS: usize = 12; // six-bit words in a frame
pub const STEPS_PER_SYMBOL: usize = 4; // quarter-symbol spectra
pub const OVERSAMPLE: usize = 2; // FFT span per symbol
pub const FILTER_LENGTH: usize = 1400; // subtraction filter taps
pub const TONE_ROWS: usize = 8; // candidate tone bins
pub const COMPLEX_CAPACITY: usize = 3200;
pub const MIN_SYNC: f32 = 1.5;
pub const FREQ_SEARCH_STEPS: usize = 5; // +/- half-Hz steps
pub const MAX_CANDIDATES: usize = 300;
pub const TAU: f32 = F32_TAU;

// Noise-baseline polynomial fit.
pub const BASELINE_DEGREE: usize = 5;
pub const BASELINE_SAMPLE_PERCENT: usize = 10;
pub const BASELINE_MIN_HZ: i32 = 500;
pub const BASELINE_MAX_HZ: i32 = 2500;

// Six-bit message alphabet, in word order.
pub const ALPHABET: &str = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+";

const fn t(a: usize, b: usize, c: usize) -> [usize; 3] {
    [a, b, c]
}

// For each coded bit, the three check equations that include it.
pub const BIT_CHECKS: [[usize; 3]; CODE_LENGTH] = [
    t(0, 24, 68),
    t(1, 4, 72),
    t(2, 31, 67),
    t(3, 50, 60),
    t(5, 62, 69),
    t(6, 32, 78),
    t(7, 49, 85),
    t(8, 36, 42),
    t(9, 40, 64),
    t(10, 13, 63),
    t(11, 74, 76),
    t(12, 22, 80),
    t(14, 15, 81),
    t(16, 55, 65),
    t(17, 52, 59),
    t(18, 30, 51),
    t(19, 66, 83),
    t(20, 28, 71),
    t(21, 23, 43),
    t(25, 34, 75),
    t(26, 35, 37),
    t(27, 39, 41),
    t(29, 53, 54),
    t(33, 48, 86),
    t(38, 56, 57),
    t(44, 73, 82),
    t(45, 61, 79),
    t(46, 47, 84),
    t(58, 70, 77),
    t(0, 49, 52),
    t(1, 46, 83),
    t(2, 24, 78),
    t(3, 5, 13),
    t(4, 6, 79),
    t(7, 33, 54),
    t(8, 35, 68),
    t(9, 42, 82),
    t(10, 22, 73),
    t(11, 16, 43),
    t(12, 56, 75),
    t(14, 26, 55),
    t(15, 27, 28),
    t(17, 18, 58),
    t(19, 39, 62),
    t(20, 34, 51),
    t(21, 53, 63),
    t(23, 61, 77),
    t(25, 31, 76),
    t(29, 71, 84),
    t(30, 64, 86),
    t(32, 38, 50),
    t(36, 47, 74),
    t(37, 69, 70),
    t(40, 41, 67),
    t(44, 66, 85),
    t(45, 80, 81),
    t(48, 65, 72),
    t(57, 59, 65),
    t(60, 64, 84),
    t(0, 13, 20),
    t(1, 12, 58),
    t(2, 66, 81),
    t(3, 31, 72),
    t(4, 35, 53),
    t(5, 42, 45),
    t(6, 27, 74),
    t(7, 32, 70),
    t(8, 48, 75),
    t(9, 57, 63),
    t(10, 47, 67),
    t(11, 18, 44),
    t(14, 49, 60),
    t(15, 21, 25),
    t(16, 71, 79),
    t(17, 39, 54),
    t(19, 34, 50),
    t(22, 24, 33),
    t(23, 62, 86),
    t(26, 38, 73),
    t(28, 77, 82),
    t(29, 69, 76),
    t(30, 68, 83),
    t(21, 36, 85),
    t(37, 40, 80),
    t(41, 43, 56),
    t(46, 52, 61),
    t(51, 55, 78),
    t(59, 74, 80),
    t(0, 38, 76),
    t(1, 15, 40),
    t(2, 30, 53),
    t(3, 35, 77),
    t(4, 44, 64),
    t(5, 56, 84),
    t(6, 13, 48),
    t(7, 20, 45),
    t(8, 14, 71),
    t(9, 19, 61),
    t(10, 16, 70),
    t(11, 33, 46),
    t(12, 67, 85),
    t(17, 22, 42),
    t(18, 63, 72),
    t(23, 47, 78),
    t(24, 69, 82),
    t(25, 79, 86),
    t(26, 31, 39),
    t(27, 55, 68),
    t(28, 62, 65),
    t(29, 41, 49),
    t(32, 36, 81),
    t(34, 59, 73),
    t(37, 54, 83),
    t(43, 51, 60),
    t(50, 52, 71),
    t(57, 58, 66),
    t(46, 55, 75),
    t(0, 18, 36),
    t(1, 60, 74),
    t(2, 7, 65),
    t(3, 59, 83),
    t(4, 33, 38),
    t(5, 25, 52),
    t(6, 31, 56),
    t(8, 51, 66),
    t(9, 11, 14),
    t(10, 50, 68),
    t(12, 13, 64),
    t(15, 30, 42),
    t(16, 19, 35),
    t(17, 79, 85),
    t(20, 47, 58),
    t(21, 39, 45),
    t(22, 32, 61),
    t(23, 29, 73),
    t(24, 41, 63),
    t(26, 48, 84),
    t(27, 37, 72),
    t(28, 43, 80),
    t(34, 67, 69),
    t(40, 62, 75),
    t(44, 48, 70),
    t(49, 57, 86),
    t(47, 53, 82),
    t(12, 54, 78),
    t(76, 77, 81),
    t(0, 1, 23),
    t(2, 5, 74),
    t(3, 55, 86),
    t(4, 43, 52),
    t(6, 49, 82),
    t(7, 9, 27),
    t(8, 54, 61),
    t(10, 28, 66),
    t(11, 32, 39),
    t(13, 15, 19),
    t(14, 34, 72),
    t(16, 30, 38),
    t(17, 35, 56),
    t(18, 45, 75),
    t(20, 41, 83),
    t(21, 33, 58),
    t(22, 25, 60),
    t(24, 59, 64),
    t(26, 63, 79),
    t(29, 36, 65),
    t(31, 44, 71),
    t(37, 50, 85),
    t(40, 76, 78),
    t(42, 55, 67),
    t(46, 73, 81),
    t(39, 51, 77),
    t(53, 60, 70),
    t(45, 57, 68),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CheckNode {
    pub count: usize,
    pub bits: [usize; 7],
}

const fn derive_check_nodes() -> [CheckNode; PARITY_BITS] {
    let mut nodes = [CheckNode {
        count: 0,
        bits: [0; 7],
    }; PARITY_BITS];

    let mut bit = 0;
    while bit < CODE_LENGTH {
        let checks = BIT_CHECKS[bit];
        let mut k = 0;
        while k < 3 {
            let check = checks[k];
            let count = nodes[check].count;
            assert!(count < 7, "JS8 parity check degree exceeds node capacity");
            nodes[check].bits[count] = bit;
            nodes[check].count = count + 1;
            k += 1;
        }
        bit += 1;
    }

    nodes
}

pub const CHECK_NODES: [CheckNode; PARITY_BITS] = derive_check_nodes();

const fn check_ldpc_graph() -> bool {
    let mut i = 0;
    while i < PARITY_BITS {
        if CHECK_NODES[i].count < 5 || CHECK_NODES[i].count > 7 {
            return false;
        }
        i += 1;
    }
    true
}

const _: () = assert!(check_ldpc_graph(), "invalid JS8 LDPC graph");

// Generator parity rows: 87 rows of 87 bits, packed as 22 hex digits each.
// The final bit of the last nibble is unused.
pub const PARITY_ROWS: [&str; PAYLOAD_BITS] = [
    "23bba830e23b6b6f50982e",
    "1f8e55da218c5df3309052",
    "ca7b3217cd92bd59a5ae20",
    "56f78313537d0f4382964e",
    "6be396b5e2e819e373340c",
    "293548a138858328af4210",
    "cb6c6afcdc28bb3f7c6e86",
    "3f2a86f5c5bd225c961150",
    "849dd2d63673481860f62c",
    "56cdaec6e7ae14b43feeee",
    "04ef5cfa3766ba778f45a4",
    "c525ae4bd4f627320a3974",
    "41fd9520b2e4abeb2f989c",
    "7fb36c24085a34d8c1dbc4",
    "40fc3e44bb7d2bb2756e44",
    "d38ab0a1d2e52a8ec3bc76",
    "3d0f929ef3949bd84d4734",
    "45d3814f504064f80549ae",
    "f14dbf263825d0bd04b05e",
    "db714f8f64e8ac7af1a76e",
    "8d0274de71e7c1a8055eb0",
    "51f81573dd4049b082de14",
    "d8f937f31822e57c562370",
    "b6537f417e61d1a7085336",
    "ecbd7c73b9cd34c3720c8a",
    "3d188ea477f6fa41317a4e",
    "1ac4672b549cd6dba79bcc",
    "a377253773ea678367c3f6",
    "0dbd816fba1543f721dc72",
    "ca4186dd44c3121565cf5c",
    "29c29dba9c545e267762fe",
    "1616d78018d0b4745ca0f2",
    "fe37802941d66dde02b99c",
    "a9fa8e50bcb032c85e3304",
    "83f640f1a48a8ebc0443ea",
    "3776af54ccfbae916afde6",
    "a8fc906976c35669e79ce0",
    "f08a91fb2e1f78290619a8",
    "cc9da55fe046d0cb3a770c",
    "d36d662a69ae24b74dcbd8",
    "40907b01280f03c0323946",
    "d037db825175d851f3af00",
    "1bf1490607c54032660ede",
    "0af7723161ec223080be86",
    "eca9afa0f6b01d92305edc",
    "7a8dec79a51e8ac5388022",
    "9059dfa2bb20ef7ef73ad4",
    "6abb212d9739dfc02580f2",
    "f6ad4824b87c80ebfce466",
    "d747bfc5fd65ef70fbd9bc",
    "612f63acc025b6ab476f7c",
    "05209a0abb530b9e7e34b0",
    "45b7ab6242b77474d9f11a",
    "6c280d2a0523d9c4bc5946",
    "f1627701a2d692fd9449e6",
    "8d9071b7e7a6a2eed6965e",
    "bf4f56e073271f6ab4bf80",
    "c0fc3ec4fb7d2bb2756644",
    "57da6d13cb96a7689b2790",
    "a9fa2eefa6f8796a355772",
    "164cc861bdd803c547f2ac",
    "cc6de59755420925f90ed2",
    "a0c0033a52ab6299802fd2",
    "b274db8abd3c6f396ea356",
    "97d4169cb33e7435718d90",
    "81cfc6f18c35b1e1f17114",
    "481a2a0df8a23583f82d6c",
    "081c29a10d468ccdbcecb6",
    "2c4142bf42b01e71076acc",
    "a6573f3dc8b16c9d19f746",
    "c87af9a5d5206abca532a8",
    "012dee2198eba82b19a1da",
    "b1ca4ea2e3d173bad4379c",
    "b33ec97be83ce413f9acc8",
    "5b0f7742bca86b8012609a",
    "37d8e0af9258b9e8c5f9b2",
    "35ad3fb0faeb5f1b0c30dc",
    "6114e08483043fd3f38a8a",
    "cd921fdf59e882683763f6",
    "95e45ecd0135aca9d6e6ae",
    "2e547dd7a05f6597aac516",
    "14cd0f642fc0c5fe3a65ca",
    "3a0a1dfd7eee29c2e827e0",
    "c8b5dffc335095dcdcaf2a",
    "3dd01a59d86310743ec752",
    "8abdb889efbe39a510a118",
    "3f231f212055371cf3e2a2",
];

/// Per-submode signal profile describing symbol rate, frame length,
/// downsampling geometry, and search/taper constants.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ModeProfile {
    pub event_mode: i32,
    pub bit_index: usize,
    pub costas_type: CostasType,

    pub nsps: usize,
    pub tx_seconds: usize,
    pub downsample_sps: usize,
    pub taper_span: usize,
    pub search_radius: usize,
    pub start_seconds: f32,
    pub baseline_offset: f32,
    pub az: f32,

    pub nmax: usize,
    pub fft_span: usize,
    pub time_step: usize,
    pub spectra: usize,
    pub downsample_factor: usize,
    pub quarter_symbol: usize,
    pub ds_fft_span: usize,
    pub ds_fft_out: usize,
    pub payload_samples: usize,
    pub step_seconds: f32,
    pub start_step: usize,
    pub bin_hz: f32,
}

impl ModeProfile {
    #[allow(clippy::too_many_arguments)]
    pub const fn new(
        event_mode: i32,
        bit_index: usize,
        costas_type: CostasType,
        symbol_samples: usize,
        tx_seconds: usize,
        downsample_sps: usize,
        taper_length: usize,
        search_radius: usize,
        start_tenths: usize,
        baseline_tenths: usize,
        az_num: usize,
        az_den: usize,
    ) -> Self {
        let nsps = symbol_samples;
        let start_seconds = (start_tenths as f32) / 10.0;
        let baseline_offset = (baseline_tenths as f32) / 10.0;
        let az = (12000.0 / (nsps as f32)) * (az_num as f32) / (az_den as f32);

        let nmax = tx_seconds * 12000;
        let fft_span = nsps * OVERSAMPLE;
        let time_step = nsps / STEPS_PER_SYMBOL;
        let spectra = nmax / time_step - 3;
        let downsample_factor = nsps / downsample_sps;
        let quarter_symbol = downsample_sps / 4;
        let ds_fft_span = nsps * taper_length;
        let ds_fft_out = ds_fft_span / downsample_factor;
        let payload_samples = CHANNEL_SYMBOLS * downsample_sps;
        let step_seconds = (time_step as f32) / 12000.0;
        let start_step = (start_seconds / step_seconds) as usize;
        let bin_hz = 12000.0 / (fft_span as f32);

        Self {
            event_mode,
            bit_index,
            costas_type,
            nsps,
            tx_seconds,
            downsample_sps,
            taper_span: taper_length,
            search_radius,
            start_seconds,
            baseline_offset,
            az,
            nmax,
            fft_span,
            time_step,
            spectra,
            downsample_factor,
            quarter_symbol,
            ds_fft_span,
            ds_fft_out,
            payload_samples,
            step_seconds,
            start_step,
            bin_hz,
        }
    }
}
pub const PROFILE_A: ModeProfile = ModeProfile::new(
    0,
    0,
    CostasType::Original,
    1920,
    15,
    32,
    100,
    62,
    5,
    400,
    64,
    100,
);
pub const PROFILE_B: ModeProfile = ModeProfile::new(
    1,
    1,
    CostasType::Modified,
    1200,
    10,
    20,
    100,
    144,
    2,
    390,
    8,
    10,
);
pub const PROFILE_C: ModeProfile = ModeProfile::new(
    2,
    2,
    CostasType::Modified,
    600,
    6,
    12,
    120,
    172,
    1,
    380,
    6,
    10,
);
pub const PROFILE_E: ModeProfile = ModeProfile::new(
    4,
    3,
    CostasType::Modified,
    3840,
    30,
    32,
    94,
    32,
    5,
    420,
    64,
    100,
);
pub const PROFILE_I: ModeProfile = ModeProfile::new(
    8,
    4,
    CostasType::Modified,
    384,
    4,
    12,
    125,
    250,
    1,
    360,
    64,
    100,
);
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ldpc_tables_have_expected_dimensions() {
        assert_eq!(ALPHABET.len(), 64);
        assert_eq!(PARITY_ROWS.len(), PAYLOAD_BITS);
        assert!(PARITY_ROWS.iter().all(|row| row.len() == 22));
        // Total check-node connections == 174 bits * 3 checks/bit == 522
        let total_edges: usize = CHECK_NODES.iter().map(|n| n.count).sum();
        assert_eq!(total_edges, CODE_LENGTH * 3);
    }
    #[test]
    fn mode_profiles_compute_derived_geometry() {
        assert_eq!(PROFILE_A.nmax, 180_000);
        assert_eq!(PROFILE_A.fft_span, 3840);
        assert_eq!(PROFILE_A.time_step, 480);
        assert_eq!(PROFILE_A.downsample_factor, 60);
        assert_eq!(PROFILE_A.payload_samples, 79 * 32);
    }
}
