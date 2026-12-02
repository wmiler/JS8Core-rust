//! Port of: `include/js8core/protocol/submode.hpp` + `src/protocol/submode.cpp`

#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SubmodeId {
    A = 0, // Normal
    B = 1, // Fast
    C = 2, // Turbo
    E = 3, // Slow
    I = 4, // Ultra
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Submode {
    pub id: SubmodeId,
    pub name: &'static str,
    pub tx_seconds: i32,
    pub symbol_samples: i32,
    pub start_delay_ms: i32,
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

#[inline]
pub const fn submodes() -> &'static [Submode] {
    &SUBMODES
}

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
