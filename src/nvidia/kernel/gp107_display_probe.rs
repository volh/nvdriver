//! GP107 display, milestone 1: a read-only probe of the DisplayPort sinks over AUX.
//!
//! Evidence class: nouveau (MIT), the driver that runs this board's displays today:
//! `nvkm/subdev/i2c/auxgm200.c` (transaction), `padgm200.c` (pad mode), `gm200.c`
//! (auto-DPCD) and `bios/i2c.c` (CCB 4.1 decode). Not derived from the 580 binary.
//! Board map from this laptop's VBIOS (DCB 4.1 and CCB, 2026-12-06): DP-1 (SOR0 link A)
//! AUX 5, DP-2 (SOR0 link B, the Thunderbolt dock) AUX 6, eDP (SOR1 link B) AUX 1.
//! The probe only reads DPCD; it writes nothing to the sink.

use core::ffi::c_void;

use crate::{clock::LinuxClock, gpu::LockedGpuRegisters};

unsafe extern "C" {
    fn nv_rs_bringup_note(pci: *mut c_void, stage: u32, value: u32);
}

const STRIDE: u32 = 0x50;
const DATA_IN: u32 = 0x00d940;
const ADDR: u32 = 0x00d950;
const CTRL: u32 = 0x00d954;
const STAT: u32 = 0x00d958;
const AUTO_DPCD: u32 = 0x00d968;
const PAD_MODE: u32 = 0x00d970;
const PAD_ENABLE: u32 = 0x00d97c;
const NATIVE_READ: u32 = 9;
const SINK_PRESENT: u32 = 0x1000_0000;

/// AUX channels probed, the dock's first.
pub(crate) const PROBE_CHANNELS: [u32; 3] = [6, 5, 1];

struct Aux<'a> {
    guard: &'a mut LockedGpuRegisters,
    clock: LinuxClock,
    base: u32,
}

impl Aux<'_> {
    fn read(&mut self, register: u32) -> Result<u32, i32> {
        self.guard.read(register + self.base)
    }

    fn write(&mut self, register: u32, value: u32) -> Result<(), i32> {
        self.guard.write(register + self.base, value)
    }

    fn mask(&mut self, register: u32, clear: u32, set: u32) -> Result<u32, i32> {
        let old = self.read(register)?;
        self.write(register, (old & !clear) | set)?;
        Ok(old)
    }

    fn delay_us(&mut self, us: u64) {
        let start = self.clock.monotonic_ns();
        while self.clock.monotonic_ns().wrapping_sub(start) < us * 1000 {
            core::hint::spin_loop();
        }
    }

    /// Poll `register` until `(value & mask) == want`, for up to `us` microseconds.
    fn wait(&mut self, register: u32, mask: u32, want: u32, us: u64) -> Result<u32, i32> {
        let start = self.clock.monotonic_ns();
        loop {
            let value = self.read(register)?;
            if value & mask == want {
                return Ok(value);
            }
            if self.clock.monotonic_ns().wrapping_sub(start) >= us * 1000 {
                return Err(-16);
            }
            core::hint::spin_loop();
        }
    }

    /// `gm200_i2c_aux_init`: wait for idle, then request the channel.
    fn acquire(&mut self) -> Result<(), i32> {
        self.wait(CTRL, 0x0701_0000, 0, 1000)?;
        self.mask(CTRL, 0x0070_0000, 0x0010_0000)?;
        self.wait(CTRL, 0x0700_0000, 0x0100_0000, 1000).map(|_| ())
    }

    /// `gm200_i2c_aux_fini`.
    fn release(&mut self) {
        let _ = self.mask(CTRL, 0x0071_0000, 0);
    }

    /// One native AUX read of `len` (1..=16) bytes at DPCD `address`.
    /// Returns the reply code (stat bits 19:16) and the bytes received.
    fn native_read(&mut self, address: u32, len: u32, data: &mut [u8; 16]) -> Result<(u32, u32), i32> {
        self.acquire()?;
        let result = self.native_read_acquired(address, len, data);
        let _ = self.mask(AUTO_DPCD, 0x0001_0000, 0x0001_0000);
        self.release();
        result
    }

    fn native_read_acquired(&mut self, address: u32, len: u32, data: &mut [u8; 16]) -> Result<(u32, u32), i32> {
        if self.read(STAT)? & SINK_PRESENT == 0 {
            return Err(-6);
        }
        self.mask(AUTO_DPCD, 0x0001_0000, 0)?;
        let ctrl = (self.read(CTRL)? & !0x0001_f1ff) | NATIVE_READ << 12 | (len - 1);
        self.write(ADDR, address)?;
        let mut retries = 0;
        let stat = loop {
            self.write(CTRL, 0x8000_0000 | ctrl)?;
            self.write(CTRL, ctrl)?;
            if retries != 0 {
                self.delay_us(400);
            }
            self.write(CTRL, 0x0001_0000 | ctrl)?;
            self.wait(CTRL, 0x0001_0000, 0, 2000).map_err(|_| -5)?;
            let stat = self.mask(STAT, 0, 0)?;
            if stat & 0x0000_0100 != 0 {
                return Err(-110);
            }
            if stat & 0x0000_0e00 != 0 {
                return Err(-5);
            }
            let reply = stat & 0x000f_0000;
            if (reply == 0x0008_0000 || reply == 0x0002_0000) && retries < 32 {
                retries += 1;
                continue;
            }
            break stat;
        };
        for word in 0..4 {
            let value = self.read(DATA_IN + word * 4)?;
            data[word as usize * 4..word as usize * 4 + 4].copy_from_slice(&value.to_le_bytes());
        }
        Ok(((stat & 0x000f_0000) >> 16, stat & 0x1f))
    }
}

/// Put the pad of AUX channel `channel` into AUX mode (`gm200_i2c_pad_mode`).
fn pad_aux_mode(guard: &mut LockedGpuRegisters, channel: u32) -> Result<(), i32> {
    let base = channel * STRIDE;
    let mode = guard.read(PAD_MODE + base)?;
    guard.write(PAD_MODE + base, (mode & !0x0000_c003) | 0x0000_0002)?;
    let enable = guard.read(PAD_ENABLE + base)?;
    guard.write(PAD_ENABLE + base, enable & !1)
}

/// Probe each channel: sink presence, then DPCD 0x000 (receiver capabilities),
/// 0x021 (MST capability) and 0x500 (branch OUI and id). Notes:
/// 0x4c4703c0 channel, 0x4c4703c6 its AUX stat (bit 28 = sink present), 0x4c4703c1 channel << 24 | address << 8 | reply,
/// 0x4c4703c2..c5 the four data words, 0x4c4703cf channel << 24 | errno.
pub(crate) fn probe(guard: &mut LockedGpuRegisters) {
    let pci = guard.pci_token();
    let note = |stage: u32, value: u32| unsafe { nv_rs_bringup_note(pci, stage, value) };
    for channel in PROBE_CHANNELS {
        if let Err(error) = pad_aux_mode(guard, channel) {
            note(0x4c47_03cf, channel << 24 | (error.unsigned_abs() & 0xffff));
            continue;
        }
        let mut aux = Aux { guard: &mut *guard, clock: LinuxClock, base: channel * STRIDE };
        let stat = aux.read(STAT).unwrap_or(u32::MAX);
        note(0x4c47_03c0, channel);
        note(0x4c47_03c6, stat);
        if stat & SINK_PRESENT == 0 {
            continue;
        }
        for (address, len) in [(0x000, 16), (0x021, 1), (0x500, 12)] {
            let mut data = [0u8; 16];
            match aux.native_read(address, len, &mut data) {
                Ok((reply, received)) => {
                    note(0x4c47_03c1, channel << 24 | address << 8 | reply << 5 | received);
                    for word in 0..4 {
                        let bytes = [data[word * 4], data[word * 4 + 1], data[word * 4 + 2], data[word * 4 + 3]];
                        note(0x4c47_03c2 + word as u32, u32::from_le_bytes(bytes));
                    }
                }
                Err(error) => note(0x4c47_03cf, channel << 24 | address << 12 | (error.unsigned_abs() & 0xfff)),
            }
        }
    }
}
