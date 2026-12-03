//! Port of: `include/js8core/protocol/submode.hpp` + `src/protocol/submode.cpp`
//! JS8 submode identifiers and timing descriptors (`Normal`, `Fast`, `Turbo`, `Slow`, `Ultra`).

#[repr(i32)]
/// Enumeration of the five supported JS8 operating submodes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SubmodeId {
    /// Normal mode (`15 s` cycle, `160 ms` symbols, `6.25 Hz` tone spacing).
    A = 0, // Normal
    /// Fast mode (`10 s` cycle, `100 ms` symbols, `10 Hz` tone spacing).
    B = 1, // Fast
    /// Turbo mode (`6 s` cycle, `50 ms` symbols, `20 Hz` tone spacing).
    C = 2, // Turbo
    /// Slow mode (`30 s` cycle, `320 ms` symbols, `3.125 Hz` tone spacing).
    E = 3, // Slow
    /// Ultra mode (`4 s` cycle, `32 ms` symbols, `31.25 Hz` tone spacing).
    I = 4, // Ultra
}

/// Timing, bandwidth, and sensitivity parameters for a single JS8 submode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Submode {
    /// Submode identifier enum.
    pub id: SubmodeId,
    /// Human-readable submode name (`"Normal"`, `"Fast"`, `"Turbo"`, `"Slow"`, `"Ultra"`).
    pub name: &'static str,
    /// Total UTC transmission cycle period in seconds (`4`, `6`, `10`, `15`, or `30`).
    pub tx_seconds: i32,
    /// Samples per symbol at [`crate::protocol::constants::JS8_RX_SAMPLE_RATE`] (`12_000` Hz).
    pub symbol_samples: i32,
    /// Guard delay after the UTC cycle boundary before tone modulation begins, in milliseconds.
    pub start_delay_ms: i32,
    /// Whether the submode is enabled by default when `EngineConfig::submodes == 0`.
    pub enabled: bool,
}

pub const SUBMODES: [Submode; 5] = [
    Submode {
        id: SubmodeId::A,
        name: "Normal",
        tx_seconds: 15,
        symbol_samples: 1920,
        start_delay_ms: 500,
        enabled: true,
    },
    Submode {
        id: SubmodeId::B,
        name: "Fast",
        tx_seconds: 10,
        symbol_samples: 1200,
        start_delay_ms: 200,
        enabled: true,
    },
    Submode {
        id: SubmodeId::C,
        name: "Turbo",
        tx_seconds: 6,
        symbol_samples: 600,
        start_delay_ms: 100,
        enabled: true,
    },
    Submode {
        id: SubmodeId::E,
        name: "Slow",
        tx_seconds: 30,
        symbol_samples: 3840,
        start_delay_ms: 500,
        enabled: true,
    },
    Submode {
        id: SubmodeId::I,
        name: "Ultra",
        tx_seconds: 4,
        symbol_samples: 384,
        start_delay_ms: 100,
        enabled: false,
    },
];

/// Returns the static slice of all five [`Submode`] descriptors.
#[inline]
pub const fn submodes() -> &'static [Submode] {
    &SUBMODES
}

/// Looks up the [`Submode`] descriptor for `id`.
#[inline]
pub const fn find(id: SubmodeId) -> Option<Submode> {
    let &[a, b, c, e, i] = &SUBMODES;
    match id {
        SubmodeId::A => Some(a),
        SubmodeId::B => Some(b),
        SubmodeId::C => Some(c),
        SubmodeId::E => Some(e),
        SubmodeId::I => Some(i),
    }
}
