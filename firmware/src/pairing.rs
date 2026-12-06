//! Pairing record (network id + keys) kept in the last application flash page, so the
//! dongle can host the link on its own from power-up.
//!
//! Self-update and the nice!nano's UF2 bootloader only erase the pages the new image occupies,
//! and memory-*.x stops the image below this page, so the record survives reflashing (the
//! dongle's bootloader DFU may wipe it).
//!
//! Two-key Pulsar link: slot-0 join uses the network key; data uplinks use a device key. Quest
//! 1/2 Touch use one key for both. Quest 3-era ECDH controllers each derive their own device key,
//! so up to [`MAX_BONDS`] of them can share one network, each with its own key, matched at join
//! time by the controller's 8-byte id. A controller not in the table falls back to `device_key`
//! (which is the network key for a pure-legacy network).

use core::ptr::{read_volatile, write_volatile};

const PAGE: u32 = 0xDF000;
const MAGIC3: u32 = 0x3352_5051; // "QPR3": network + per-controller device keys
const MAGIC2: u32 = 0x3252_5051; // "QPR2": network + one device key (pre-multi-controller)
/// Per-controller ECDH bonds that fit in the record (data slots are 1..4).
pub const MAX_BONDS: usize = 4;
/// QPR3: magic, network_id, key[16], device_key[16], n_bonds, MAX_BONDS x (id[8], key[16]), crc.
const WORDS: usize = 11 + 6 * MAX_BONDS + 1;
const WORDS2: usize = 11; // QPR2 layout, still read for an un-migrated dongle.

const NVMC_READY: u32 = 0x4001_E400;
const NVMC_CONFIG: u32 = 0x4001_E504;
const NVMC_ERASEPAGE: u32 = 0x4001_E508;

/// One ECDH controller's data key, matched to the controller by its 8-byte main-link id.
#[derive(Clone, Copy)]
pub struct Bond {
    pub id: [u8; 8],
    pub device_key: [u8; 16],
}

pub const NO_BOND: Bond = Bond { id: [0; 8], device_key: [0; 16] };

#[derive(Clone, Copy)]
pub struct Pairing {
    pub network_id: u32,
    /// Connection/network key: slot-0 join (and, for non-ECDH controllers, data too).
    pub key: [u8; 16],
    /// Default data key for a controller not listed in `bonds` (= `key` for a legacy network).
    pub device_key: [u8; 16],
    /// Per-controller ECDH data keys; the first `n_bonds` entries are valid.
    pub bonds: [Bond; MAX_BONDS],
    pub n_bonds: u8,
}

impl Pairing {
    pub const fn empty() -> Self {
        Pairing { network_id: 0, key: [0; 16], device_key: [0; 16], bonds: [NO_BOND; MAX_BONDS], n_bonds: 0 }
    }

    /// Flatten the bond table into (id, device_key) tuples for `link::start`.
    pub fn bond_tuples(&self) -> heapless::Vec<([u8; 8], [u8; 16]), MAX_BONDS> {
        let mut v = heapless::Vec::new();
        for b in &self.bonds[..self.n_bonds as usize] {
            let _ = v.push((b.id, b.device_key));
        }
        v
    }
}

fn key_word(k: &[u8; 16], i: usize) -> u32 {
    u32::from_le_bytes([k[4 * i], k[4 * i + 1], k[4 * i + 2], k[4 * i + 3]])
}

fn words(p: &Pairing) -> [u32; WORDS] {
    let mut w = [0u32; WORDS];
    w[0] = MAGIC3;
    w[1] = p.network_id;
    for i in 0..4 {
        w[2 + i] = key_word(&p.key, i);
        w[6 + i] = key_word(&p.device_key, i);
    }
    w[10] = p.n_bonds.min(MAX_BONDS as u8) as u32;
    for (j, b) in p.bonds.iter().enumerate() {
        let base = 11 + 6 * j;
        w[base] = u32::from_le_bytes([b.id[0], b.id[1], b.id[2], b.id[3]]);
        w[base + 1] = u32::from_le_bytes([b.id[4], b.id[5], b.id[6], b.id[7]]);
        for i in 0..4 {
            w[base + 2 + i] = key_word(&b.device_key, i);
        }
    }
    w[WORDS - 1] = checksum(&w[..WORDS - 1]);
    w
}

fn checksum(w: &[u32]) -> u32 {
    w.iter().fold(0x811C_9DC5u32, |h, &x| (h ^ x).wrapping_mul(0x0100_0193))
}

/// A fresh network: random id (radio-address friendly) and random 128-bit key, from the hardware RNG.
pub fn generate() -> Pairing {
    let mut key = [0u8; 16];
    for b in key.iter_mut() {
        *b = rng_byte();
    }
    loop {
        let id = u32::from_le_bytes([rng_byte(), rng_byte(), rng_byte(), rng_byte()]);
        // Nordic guidance for radio addresses: plenty of bit transitions, no long runs.
        let transitions = (id ^ (id >> 1)) & 0x7FFF_FFFF;
        let has_run = (0..27).any(|i| (id >> i) & 0x3F == 0 || (id >> i) & 0x3F == 0x3F);
        if transitions.count_ones() >= 10 && !has_run && id != crate::radio::ADV_BASE {
            // Non-ECDH controllers use one link key for both roles.
            return Pairing { network_id: id, key, device_key: key, bonds: [NO_BOND; MAX_BONDS], n_bonds: 0 };
        }
    }
}

fn rng_byte() -> u8 {
    const RNG: u32 = 0x4000_D000;
    unsafe {
        write_volatile((RNG + 0x504) as *mut u32, 1); // CONFIG: bias correction
        write_volatile((RNG + 0x100) as *mut u32, 0); // EVENTS_VALRDY
        write_volatile(RNG as *mut u32, 1); // TASKS_START
        while read_volatile((RNG + 0x100) as *const u32) == 0 {}
        write_volatile((RNG + 0x004) as *mut u32, 1); // TASKS_STOP
        read_volatile((RNG + 0x508) as *const u32) as u8
    }
}

/// Erase the stored pairing (the controllers then need pairing again).
pub fn forget() {
    critical_section::with(|_| unsafe {
        write_volatile(NVMC_CONFIG as *mut u32, 2);
        write_volatile(NVMC_ERASEPAGE as *mut u32, PAGE);
        wait_ready();
        write_volatile(NVMC_CONFIG as *mut u32, 0);
    });
}

fn read_key(w: &[u32], base: usize) -> [u8; 16] {
    let mut k = [0u8; 16];
    for i in 0..4 {
        k[4 * i..4 * i + 4].copy_from_slice(&w[base + i].to_le_bytes());
    }
    k
}

pub fn load() -> Option<Pairing> {
    let mut w = [0u32; WORDS];
    for (i, x) in w.iter_mut().enumerate() {
        *x = unsafe { read_volatile((PAGE + 4 * i as u32) as *const u32) };
    }
    if w[0] == MAGIC3 && w[WORDS - 1] == checksum(&w[..WORDS - 1]) {
        let mut p = Pairing {
            network_id: w[1],
            key: read_key(&w, 2),
            device_key: read_key(&w, 6),
            bonds: [NO_BOND; MAX_BONDS],
            n_bonds: (w[10] as usize).min(MAX_BONDS) as u8,
        };
        for (j, b) in p.bonds.iter_mut().enumerate() {
            let base = 11 + 6 * j;
            b.id[..4].copy_from_slice(&w[base].to_le_bytes());
            b.id[4..].copy_from_slice(&w[base + 1].to_le_bytes());
            b.device_key = read_key(&w, base + 2);
        }
        return Some(p);
    }
    // An un-migrated dongle: QPR2 is one network + one device key, no per-controller table.
    if w[0] == MAGIC2 && w[WORDS2 - 1] == checksum(&w[..WORDS2 - 1]) {
        return Some(Pairing {
            network_id: w[1],
            key: read_key(&w, 2),
            device_key: read_key(&w, 6),
            bonds: [NO_BOND; MAX_BONDS],
            n_bonds: 0,
        });
    }
    None
}

fn wait_ready() {
    while unsafe { read_volatile(NVMC_READY as *const u32) } == 0 {}
}

/// Erase the page and write the record (always in the current QPR3 layout). The CPU stalls for the
/// ~85 ms erase, so callers stop the radio first.
pub fn store(p: &Pairing) -> bool {
    let w = words(p);
    critical_section::with(|_| unsafe {
        write_volatile(NVMC_CONFIG as *mut u32, 2);
        write_volatile(NVMC_ERASEPAGE as *mut u32, PAGE);
        wait_ready();
        write_volatile(NVMC_CONFIG as *mut u32, 1);
        for (i, &x) in w.iter().enumerate() {
            write_volatile((PAGE + 4 * i as u32) as *mut u32, x);
            wait_ready();
        }
        write_volatile(NVMC_CONFIG as *mut u32, 0);
    });
    load().is_some_and(|q| q.network_id == p.network_id && q.key == p.key && q.device_key == p.device_key
        && q.n_bonds == p.n_bonds.min(MAX_BONDS as u8))
}
