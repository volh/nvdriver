//! GP107 display, milestone 2b: display engine init, instance memory with its
//! object hash table, and the core channel, checked with a capabilities
//! request and an UPDATE completion notifier.
//!
//! Evidence class: nouveau (MIT), which drives this board's displays:
//! `gf119_disp_init`, `nv50_disp_oneinit` (64 KiB instance memory, 0x1000-byte
//! RAMHT), `nvkm_ramht_hash`/`nvkm_ramht_update`, `gf119_disp_dmac_bind`,
//! `gf119_dmaobj_bind` (VRAM pitch flags 0x9), `gp102_disp_core_init`,
//! `gf119_disp_core_fini`, `gf119_disp_fini`, `nv50_dmac_kick`, and the
//! dispnv50 core507d/core907d methods (class headers cl507d.h, cl507c.h).
//! Not derived from the 580 binary. Diagnostic only (gp107_display_probe):
//! the core channel and engine interrupts are shut down again at the end.

use super::{nv_rs_bringup_note, LiveEngine};
use crate::clock::LinuxClock;

unsafe extern "C" {
    fn nv_rs_os_sleep_us(microseconds: u32);
}

const INST_BYTES: u64 = 0x1_0000;
const RAMHT_BITS: u32 = 9; // 0x1000 bytes / 8 = 0x200 entries
const SYNC_CTXDMA_OFFSET: u32 = 0x1000; // first object after the RAMHT
const SYNC_HANDLE: u32 = 0xf000_0000; // NV50_DISP_HANDLE_SYNCBUF
const CORE_CHID: u32 = 0;

const CORE_CTRL: u32 = 0x61_0490;
const CORE_USER_PUT: u32 = 0x64_0000;
const CORE_USER_GET: u32 = 0x64_0004;
const PUSH_BYTES: u32 = 0x1000;
const PUSH_JUMP: u32 = 1 << 29;

// cl507d.h method offsets (EVO core channel).
const UPDATE: u32 = 0x80;
const SET_NOTIFIER_CONTROL: u32 = 0x84;
const SET_CONTEXT_DMA_NOTIFIER: u32 = 0x88;
const GET_CAPABILITIES: u32 = 0x8c;
const NOTIFY_ENABLE: u32 = 1 << 31;

/// cl507c.h: opcode METHOD (0), count in 27:18, method offset in 11:2.
const fn method(offset: u32, count: u32) -> u32 {
    count << 18 | offset
}

fn ramht_hash(chid: u32, handle: u32) -> u32 {
    let mut hash = 0;
    let mut data = handle;
    while data != 0 {
        hash ^= data & ((1 << RAMHT_BITS) - 1);
        data >>= RAMHT_BITS;
    }
    hash ^ chid << (RAMHT_BITS - 4)
}

impl LiveEngine {
    fn display_note(&self, stage: u32, value: u32) {
        unsafe { nv_rs_bringup_note(self.pci, stage, value) };
    }

    fn display_mask(&self, register: u32, clear: u32, set: u32) -> Result<(), i32> {
        let value = self.read_pci_checked(u64::from(register)).ok_or(-5)?;
        self.write_pascal_register(u64::from(register), (value & !clear) | set)
    }

    /// Poll until `(register & mask) == want`, up to `ms` milliseconds.
    fn display_wait(&self, register: u32, mask: u32, want: u32, ms: u64) -> Result<u32, i32> {
        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            let value = self.read_pci_checked(u64::from(register)).ok_or(-5)?;
            if value & mask == want {
                return Ok(value);
            }
            if clock.monotonic_ns().wrapping_sub(start) >= ms * 1_000_000 {
                return Err(-110);
            }
            core::hint::spin_loop();
        }
    }

    fn display_wait_vram(&self, address: u64, mask: u32, want: u32, ms: u64) -> Result<u32, i32> {
        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            let value = self.pramin_read32_checked(address).ok_or(-5)?;
            if value & mask == want {
                return Ok(value);
            }
            if clock.monotonic_ns().wrapping_sub(start) >= ms * 1_000_000 {
                return Err(-110);
            }
            core::hint::spin_loop();
        }
    }

    /// `gf119_disp_init` for GP107 (4 heads, SOR mask from 0x612004, no DACs).
    fn gp107_display_engine_init(&self, inst: u64) -> Result<(), i32> {
        let masks = self.read_pci_checked(0x61_2004).ok_or(-5)?;
        for head in 0..4u32 {
            if masks & (1 << head) == 0 {
                continue;
            }
            let offset = head * 0x800;
            for (from, to) in [(0x61_6104, 0x61_01b4), (0x61_6108, 0x61_01b8), (0x61_610c, 0x61_01bc)] {
                let value = self.read_pci_checked(u64::from(from + offset)).ok_or(-5)?;
                self.write_pascal_register(u64::from(to + offset), value)?;
            }
        }
        for sor in 0..8u32 {
            if masks & (0x100 << sor) == 0 {
                continue;
            }
            let value = self.read_pci_checked(u64::from(0x61_c000 + sor * 0x800)).ok_or(-5)?;
            self.write_pascal_register(u64::from(0x63_01c4 + sor * 0x800), value)?;
        }
        if self.read_pci_checked(0x61_00ac).ok_or(-5)? & 0x100 != 0 {
            self.write_pascal_register(0x61_00ac, 0x100)?;
            self.display_mask(0x61_94e8, 1, 0)?;
            self.display_wait(0x61_94e8, 2, 0, 2000)?;
        }
        self.write_pascal_register(0x61_0010, (inst >> 8) as u32 | 9)?;
        self.write_pascal_register(0x61_0090, 0)?;
        self.write_pascal_register(0x61_00a0, 0)?;
        self.write_pascal_register(0x61_00b0, 0x307)?;
        for head in 0..4u32 {
            if masks & (1 << head) != 0 {
                self.display_mask(0x61_6308 + head * 0x800, 0x111, 0x10)?;
            }
        }
        Ok(())
    }

    /// Write `words` at the core channel's PUT and kick (`nv50_dmac_kick`).
    /// When they would not fit before the last word of the 4 KiB push
    /// buffer, jump back to its start first (Nouveau's `nv50_dmac_wind`:
    /// wait for GET to leave 0 so that PUT never equals GET, then
    /// `PUSH_JUMP(0)`, opcode 1 in bits 31:29).
    fn gp107_core_push(&self, push: u64, put: &mut u32, words: &[u32]) -> Result<(), i32> {
        let bytes = words.len() as u32 * 4;
        if bytes > PUSH_BYTES - 4 {
            return Err(-22);
        }
        if *put + bytes > PUSH_BYTES - 4 {
            let mut clock = LinuxClock;
            let start = clock.monotonic_ns();
            while self.reg(CORE_USER_GET)? == 0 {
                if clock.monotonic_ns().wrapping_sub(start) >= 2_000_000_000 {
                    return Err(-110);
                }
                core::hint::spin_loop();
            }
            self.write_gp107_pramin_words(push + u64::from(*put), &[PUSH_JUMP])?;
            *put = 0;
        }
        self.write_gp107_pramin_words(push + u64::from(*put), words)?;
        *put += words.len() as u32 * 4;
        self.flush_pascal_bar1()?;
        self.write_pascal_register(u64::from(CORE_USER_PUT), *put)
    }

    /// Milestone 2b. Notes: 0x4c4703f0 step << 24 | errno on failure;
    /// 0x4c4703f1 instance base >> 12; 0x4c4703f2 core control after init;
    /// 0x4c4703f3 capabilities notifier word; 0x4c4703f4 completion notifier
    /// word; 0x4c4703f5 core control after shutdown.
    #[inline(never)]
    pub(super) fn gp107_display_bringup(&mut self) {
        if let Err((step, error)) = self.gp107_display_core() {
            self.display_note(0x4c47_03f0, step << 24 | (error.unsigned_abs() & 0xffff));
        } else {
            self.gp107_display_show();
        }
        // Shut the core channel and engine interrupts down again
        // (`gf119_disp_core_fini`, `gf119_disp_fini`).
        let _ = self.display_mask(CORE_CTRL, 0x10, 0);
        let _ = self.display_mask(CORE_CTRL, 0x3, 0);
        let _ = self.display_wait(CORE_CTRL, 0x001e_0000, 0, 2000);
        let _ = self.write_pascal_register(0x61_00b0, 0);
        self.display_note(0x4c47_03f5, self.read_pci_checked(u64::from(CORE_CTRL)).unwrap_or(u32::MAX));
    }

    fn gp107_display_core(&mut self) -> Result<(), (u32, i32)> {
        let inst = self.alloc_vram(INST_BYTES, INST_BYTES).ok_or((1, -12))?;
        let push = self.alloc_vram(u64::from(PUSH_BYTES), 0x1000).ok_or((1, -12))?;
        let sync = self.alloc_vram(0x1000, 0x1000).ok_or((1, -12))?;
        self.display_note(0x4c47_03f1, (inst >> 12) as u32);
        for (base, bytes) in [(inst, INST_BYTES), (push, 0x1000), (sync, 0x1000)] {
            self.pramin_zero_pascal_checked(base, bytes).map_err(|e| (2, e))?;
        }
        // Context DMA for the notifier buffer, and its RAMHT entry.
        let ctxdma = inst + u64::from(SYNC_CTXDMA_OFFSET);
        let object = [0x9, (sync >> 8) as u32, ((sync + 0xfff) >> 8) as u32, 0, 0, 0];
        self.write_gp107_pramin_words(ctxdma, &object).map_err(|e| (3, e))?;
        let slot = ramht_hash(CORE_CHID, SYNC_HANDLE);
        let context = CORE_CHID << 27 | 1 | SYNC_CTXDMA_OFFSET << 9;
        self.write_gp107_pramin_words(inst + u64::from(slot) * 8, &[SYNC_HANDLE, context])
            .map_err(|e| (3, e))?;
        self.flush_pascal_bar1().map_err(|e| (3, e))?;
        self.gp107_display_engine_init(inst).map_err(|e| (4, e))?;
        // gp102_disp_core_init.
        let init = (|| {
            self.write_pascal_register(0x61_1494, (push >> 8) as u32 | 1)?;
            self.write_pascal_register(0x61_1498, 0x1_0000)?;
            self.write_pascal_register(0x61_149c, 1)?;
            self.display_mask(CORE_CTRL, 0x10, 0x10)?;
            self.write_pascal_register(u64::from(CORE_USER_PUT), 0)?;
            self.write_pascal_register(u64::from(CORE_CTRL), 0x0100_0013)?;
            self.display_wait(CORE_CTRL, 0x8000_0000, 0, 2000)
        })();
        self.display_note(0x4c47_03f2, self.read_pci_checked(u64::from(CORE_CTRL)).unwrap_or(u32::MAX));
        init.map_err(|e| (5, e))?;
        // core507d_init + core907d_caps_init: notifier context, then
        // GET_CAPABILITIES with the notifier enabled; NV907D_CORE_NOTIFIER_3
        // CAPABILITIES_4 (word 4) bit 0 becomes DONE.
        let mut put = 0;
        self.gp107_core_push(push, &mut put, &[
            method(SET_CONTEXT_DMA_NOTIFIER, 1), SYNC_HANDLE,
            method(SET_NOTIFIER_CONTROL, 1), NOTIFY_ENABLE,
            method(GET_CAPABILITIES, 1), 0,
            method(SET_NOTIFIER_CONTROL, 1), 0,
        ]).map_err(|e| (6, e))?;
        let caps = self.display_wait_vram(sync + 0x10, 1, 1, 2000);
        self.display_note(0x4c47_03f3, self.pramin_read32_checked(sync + 0x10).unwrap_or(u32::MAX));
        caps.map_err(|e| (7, e))?;
        // core507d_update with a completion notifier at offset 0.
        self.gp107_core_push(push, &mut put, &[
            method(SET_NOTIFIER_CONTROL, 1), NOTIFY_ENABLE,
            method(UPDATE, 2), 0, 0,
        ]).map_err(|e| (8, e))?;
        let done = self.display_wait_vram(sync, 1, 1, 2000);
        self.display_note(0x4c47_03f4, self.pramin_read32_checked(sync).unwrap_or(u32::MAX));
        done.map_err(|e| (9, e))?;
        self.gp107_display_core_state = Some((inst, push, sync, put));
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Milestone 2c: DP link training on DP-2 (SOR0 link B, AUX 6) to the dock's
// hub at HBR2 x4, single-stream. Sequences from nouveau (MIT): dp.c
// (nvkm_dp_train*), gm200.c (drive), gm107.c (pattern), gf119.c (links),
// g94.c (lane power), nv50.c (SOR power), bios/dp.c (DP table 4.2, dpcfg),
// auxgm200.c (AUX). DPCD addresses from the DisplayPort layout.

use core::ffi::c_void;
use nv_rs_core::gpu::vbios_init::{self, InitContext, InitIo};

unsafe extern "C" {
    fn nv_rs_pci_read8(pci: *mut c_void, offset: u64, value: *mut u8) -> i32;
    fn nv_rs_pci_write8(pci: *mut c_void, offset: u64, value: u8) -> i32;
}

const DP2_AUX: u32 = 6;
const DP2_SOR: u32 = 0;
const DP2_LINK: u8 = 2; // link B
const DP2_HASHT: u16 = 0x0006;
const DP2_HASHM: u16 = 0x0f81;
const DP2_CONNECTOR: u8 = 0x46;
use nv_rs_core::gpu::gp107_display_mode::{gt215_pll, pll_limits, DpLink, Raster, Timing};

fn rom8(rom: &[u8], at: usize) -> Result<u8, i32> {
    rom.get(at).copied().ok_or(-22)
}

fn rom16(rom: &[u8], at: usize) -> Result<usize, i32> {
    Ok(usize::from(rom8(rom, at)?) | usize::from(rom8(rom, at + 1)?) << 8)
}

fn bit_entry(rom: &[u8], id: u8) -> Result<usize, i32> {
    let sig = rom.windows(5).position(|w| w == b"\xff\xb8BIT").ok_or(-2)?;
    let (size, count) = (usize::from(rom8(rom, sig + 9)?), usize::from(rom8(rom, sig + 10)?));
    for index in 0..count {
        let entry = sig + 12 + index * size;
        if rom8(rom, entry)? == id {
            return rom16(rom, entry + 4);
        }
    }
    Err(-2)
}

/// DP Info table 4.x output entry for DP-2 (`nvbios_dpout_match`).
struct DpOut {
    table: usize,
    entry: usize,
    flags: u8,
    scripts: [u16; 5], // before, after, enable spread, disable spread, disable LT
    lnkcmp: usize,
}

fn dp_output(rom: &[u8]) -> Result<DpOut, i32> {
    let table = rom16(rom, bit_entry(rom, b'd')?)?;
    if !(0x40..=0x42).contains(&rom8(rom, table)?) {
        return Err(-95);
    }
    let (hdr, len, cnt) = (usize::from(rom8(rom, table + 1)?), usize::from(rom8(rom, table + 2)?), rom8(rom, table + 3)?);
    for index in 0..usize::from(cnt) {
        let entry = rom16(rom, table + hdr + index * len)?;
        if entry == 0 || rom16(rom, entry)? as u16 != DP2_HASHT || (rom16(rom, entry + 2)? as u16) & DP2_HASHM != DP2_HASHM {
            continue;
        }
        let script = |at: usize| rom16(rom, entry + at).map(|v| v as u16);
        return Ok(DpOut {
            table,
            entry,
            flags: rom8(rom, entry + 4)?,
            scripts: [script(5)?, script(7)?, script(0xb)?, script(0xd)?, script(0xf)?],
            lnkcmp: rom16(rom, entry + 9)?,
        });
    }
    Err(-2)
}

/// Drive levels (dc, pe, tx_pu) for (post-cursor2, swing, pre-emphasis),
/// `nvbios_dpcfg_match` for DP table 4.2.
fn dp_drive_cfg(rom: &[u8], out: &DpOut, pc: u8, vs: u8, pe: u8) -> Result<(u8, u8, u8), i32> {
    const VSOFF: [usize; 4] = [0, 4, 7, 9];
    let ver = rom8(rom, out.table)?;
    let (hdr, len, cnt) = (usize::from(rom8(rom, out.table + 1)?), usize::from(rom8(rom, out.table + 2)?), usize::from(rom8(rom, out.table + 3)?));
    let cfg_hdr = hdr + len * cnt;
    let cfg_len = usize::from(rom8(rom, out.table + 6)?);
    let cfg_cnt = usize::from(rom8(rom, out.table + 7)?) * usize::from(rom8(rom, out.table + 5)?);
    let mut index = usize::from(pc) * 10 + VSOFF[usize::from(vs & 3)] + usize::from(pe);
    if ver >= 0x42 {
        index += usize::from(rom8(rom, out.entry + 0x11)?) * 10;
    } else if rom8(rom, out.table + 1)? >= 0x12 {
        index += usize::from(rom8(rom, out.entry + 0x11)?) * 40;
    }
    if index >= cfg_cnt {
        return Err(-34);
    }
    let at = out.table + cfg_hdr + index * cfg_len;
    if ver >= 0x42 {
        Ok((rom8(rom, at)?, rom8(rom, at + 1)?, rom8(rom, at + 2)?))
    } else {
        Ok((rom8(rom, at + 1)?, rom8(rom, at + 2)?, rom8(rom, at + 3)?))
    }
}

struct ScriptIo<'a> {
    engine: &'a LiveEngine,
}

impl InitIo for ScriptIo<'_> {
    fn rd32(&mut self, reg: u32) -> u32 {
        self.engine.read_pci_checked(u64::from(reg)).unwrap_or(0)
    }
    fn wr32(&mut self, reg: u32, value: u32) {
        let _ = self.engine.write_pascal_register(u64::from(reg), value);
    }
    fn rd_aux(&mut self, addr: u32) -> Option<u8> {
        let mut byte = [0u8; 1];
        self.engine.dpcd_read(addr, &mut byte).ok().map(|_| byte[0])
    }
    fn wr_aux(&mut self, addr: u32, value: u8) {
        let _ = self.engine.dpcd_write(addr, &[value]);
    }
    fn rd_vga(&mut self, port: u16) -> u8 {
        let mut value = 0u8;
        let _ = unsafe { nv_rs_pci_read8(self.engine.pci, 0x60_1000 + u64::from(port), &mut value) };
        value
    }
    fn wr_vga(&mut self, port: u16, value: u8) {
        let _ = unsafe { nv_rs_pci_write8(self.engine.pci, 0x60_1000 + u64::from(port), value) };
    }
    fn delay_us(&mut self, us: u32) {
        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        while clock.monotonic_ns().wrapping_sub(start) < u64::from(us) * 1000 {
            core::hint::spin_loop();
        }
    }
}

impl LiveEngine {
    fn reg(&self, register: u32) -> Result<u32, i32> {
        self.read_pci_checked(u64::from(register)).ok_or(-5)
    }

    /// One AUX transaction on DP-2's channel (`gm200_i2c_aux_xfer`).
    /// `kind` 8 = native write, 9 = native read; 1..=16 bytes.
    fn aux_xfer(&self, kind: u32, addr: u32, data: &mut [u8]) -> Result<u32, i32> {
        let base = DP2_AUX * 0x50;
        let (ctrl_reg, stat_reg) = (0xd954 + base, 0xd958 + base);
        let len = data.len() as u32;
        if len > 16 {
            return Err(-22);
        }
        let read = kind & 1 == 1;
        self.display_wait(ctrl_reg, 0x0701_0000, 0, 1)?;
        self.display_mask(ctrl_reg, 0x0070_0000, 0x0010_0000)?;
        let result = (|| {
            self.display_wait(ctrl_reg, 0x0700_0000, 0x0100_0000, 1)?;
            if self.reg(stat_reg)? & 0x1000_0000 == 0 {
                return Err(-6);
            }
            self.display_mask(0xd968 + base, 0x0001_0000, 0)?;
            if !read && len != 0 {
                for word in 0..4u32 {
                    let mut value = 0u32;
                    for byte in 0..4u32 {
                        let index = (word * 4 + byte) as usize;
                        if index < data.len() {
                            value |= u32::from(data[index]) << (byte * 8);
                        }
                    }
                    self.write_pascal_register(u64::from(0xd930 + base + word * 4), value)?;
                }
            }
            let size = if len == 0 { 0x100 } else { len - 1 };
            let ctrl = (self.reg(ctrl_reg)? & !0x0001_f1ff) | kind << 12 | size;
            self.write_pascal_register(u64::from(0xd950 + base), addr)?;
            let mut retries = 0;
            let stat = loop {
                self.write_pascal_register(u64::from(ctrl_reg), 0x8000_0000 | ctrl)?;
                self.write_pascal_register(u64::from(ctrl_reg), ctrl)?;
                if retries != 0 {
                    ScriptIo { engine: self }.delay_us(400);
                }
                self.write_pascal_register(u64::from(ctrl_reg), 0x0001_0000 | ctrl)?;
                self.display_wait(ctrl_reg, 0x0001_0000, 0, 2)?;
                let stat = self.reg(stat_reg)?;
                self.write_pascal_register(u64::from(stat_reg), stat)?;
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
            if read && len != 0 {
                for word in 0..4u32 {
                    let value = self.reg(0xd940 + base + word * 4)?;
                    for byte in 0..4u32 {
                        let index = (word * 4 + byte) as usize;
                        if index < data.len() {
                            data[index] = core::hint::black_box((value >> (byte * 8)) as u8);
                        }
                    }
                }
            }
            Ok((stat & 0x000f_0000) >> 16)
        })();
        let _ = self.display_mask(0xd968 + base, 0x0001_0000, 0x0001_0000);
        let _ = self.display_mask(ctrl_reg, 0x0071_0000, 0);
        result
    }

    fn dpcd_read(&self, addr: u32, out: &mut [u8]) -> Result<(), i32> {
        for (index, chunk) in out.chunks_mut(16).enumerate() {
            if self.aux_xfer(9, addr + index as u32 * 16, chunk)? != 0 {
                return Err(-5);
            }
        }
        Ok(())
    }

    fn dpcd_write(&self, addr: u32, data: &[u8]) -> Result<(), i32> {
        let mut buf = [0u8; 16];
        for (index, chunk) in data.chunks(16).enumerate() {
            for (i, byte) in chunk.iter().enumerate() {
                buf[i] = core::hint::black_box(*byte);
            }
            if self.aux_xfer(8, addr + index as u32 * 16, &mut buf[..chunk.len()])? != 0 {
                return Err(-5);
            }
        }
        Ok(())
    }

    /// EDID base block over I2C-over-AUX (DDC address 0x50): offset write with
    /// MOT, 16-byte reads with MOT, then an address-only read to stop.
    fn edid_read(&self, out: &mut [u8; 128]) -> Result<(), i32> {
        self.edid_read_block(0, out)?;
        if out[..8] != [0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0] {
            return Err(-74);
        }
        Ok(())
    }

    /// One 128-byte EDID block (0..=7). Blocks 2 and up select their E-DDC
    /// segment (`block / 2`) at I2C address 0x30 first, as the kernel's
    /// `drm_do_probe_ddc_edid` does; the offset within the segment goes to 0x50.
    fn edid_read_block(&self, block: u8, out: &mut [u8; 128]) -> Result<(), i32> {
        const I2C_WRITE_MOT: u32 = 0x4;
        const I2C_READ_MOT: u32 = 0x5;
        const I2C_READ: u32 = 0x1;
        if block > 7 {
            return Err(-22);
        }
        let mut segment = [block / 2];
        let mut offset = [(block % 2) * 128];
        let result = (|| {
            if segment[0] != 0 && self.aux_xfer(I2C_WRITE_MOT, 0x30, &mut segment)? != 0 {
                return Err(-5);
            }
            if self.aux_xfer(I2C_WRITE_MOT, 0x50, &mut offset)? != 0 {
                return Err(-5);
            }
            for chunk in out.chunks_mut(16) {
                let mut buf = [0u8; 16];
                if self.aux_xfer(I2C_READ_MOT, 0x50, &mut buf)? != 0 {
                    return Err(-5);
                }
                for (i, byte) in chunk.iter_mut().enumerate() {
                    *byte = core::hint::black_box(buf[i]);
                }
            }
            Ok(())
        })();
        let _ = self.aux_xfer(I2C_READ, 0x50, &mut []);
        result
    }

    fn run_script(&self, rom: &[u8], script: u16, dp_flags: u8) -> Result<(), i32> {
        let ctx = InitContext {
            or: Some(DP2_SOR),
            link: DP2_LINK,
            head: Some(0),
            connector_type: Some(DP2_CONNECTOR),
            dp_flags: Some(dp_flags),
        };
        vbios_init::run(rom, script, ctx, &mut ScriptIo { engine: self }).map_err(|error| {
            let code = match error {
                vbios_init::InitError::Unsupported { opcode, .. } => 0x100 | u32::from(opcode),
                vbios_init::InitError::BadRegister(_) => 0x200,
                vbios_init::InitError::MissingContext(_) => 0x300,
                _ => 0x400,
            };
            self.display_note(0x4c47_0405, u32::from(script) << 16 | code);
            -5
        })
    }

    /// `nv50_sor_power` (normal state, powered up) for one SOR.
    fn sor_power_up(&self, sor: u32) -> Result<(), i32> {
        let soff = sor * 0x800;
        self.display_wait(0x61_c004 + soff, 0x8000_0000, 0, 2000)?;
        self.display_mask(0x61_c004 + soff, 0x8000_0001, 0x8000_0001)?;
        self.display_wait(0x61_c004 + soff, 0x8000_0000, 0, 2000)?;
        self.display_wait(0x61_c030 + soff, 0x1000_0000, 0, 2000).map(|_| ())
    }

    /// Sink status 0x202..0x207: [lane0_1, lane2_3, align, sink, adjust0_1, adjust2_3].
    fn dp_sense(&self, stat: &mut [u8; 6], delay_us: u32) -> Result<(), i32> {
        ScriptIo { engine: self }.delay_us(delay_us);
        self.dpcd_read(0x202, &mut stat[..])
    }

    /// Apply the sink's requested swing/pre-emphasis (`nvkm_dp_train_drive`).
    fn dp_drive(&self, rom: &[u8], out: &DpOut, lanes: u32, stat: &[u8; 6], conf: &mut [u8; 4]) -> Result<(), i32> {
        let loff = DP2_SOR * 0x800 + 0x80;
        for lane in 0..lanes as usize {
            let adjust = (stat[4 + (lane >> 1)] >> ((lane & 1) * 4)) & 0xf;
            let (mut pre, mut swing) = ((adjust & 0x0c) >> 2, adjust & 0x03);
            let high_swing = 3 - pre;
            if pre >= 3 {
                pre = 3 | 0x04;
                swing = 3 - (pre & 3);
            } else if swing >= high_swing {
                swing = high_swing | 0x04;
            }
            conf[lane] = (pre << 3) | swing;
            let (dc, pe, pu) = dp_drive_cfg(rom, out, 0, swing & 3, pre & 3)?;
            let shift = lane as u32 * 8;
            let dc_reg = self.reg(0x61_c118 + loff)? & !(0xff << shift);
            let pe_reg = self.reg(0x61_c120 + loff)? & !(0xff << shift);
            let mut pu_reg = self.reg(0x61_c130 + loff)?;
            let pu = u32::from(pu & 0x0f);
            if (pu_reg & 0x0f00) < (pu << 8) || lane == 0 {
                pu_reg = (pu_reg & !0x0f00) | (pu << 8);
            }
            self.write_pascal_register(u64::from(0x61_c118 + loff), dc_reg | u32::from(dc) << shift)?;
            self.write_pascal_register(u64::from(0x61_c120 + loff), pe_reg | u32::from(pe) << shift)?;
            self.write_pascal_register(u64::from(0x61_c130 + loff), pu_reg)?;
            let pc_reg = self.reg(0x61_c13c + loff)? & !(0xff << shift);
            self.write_pascal_register(u64::from(0x61_c13c + loff), pc_reg)?;
        }
        self.dpcd_write(0x103, &conf[..lanes as usize])
    }

    /// Training pattern on source and sink (`nvkm_dp_train_pattern`, link B).
    fn dp_pattern(&self, pattern: u8) -> Result<(), i32> {
        let data = match pattern {
            0 => 0x1010_1010,
            1 => 0x0101_0101,
            2 => 0x0202_0202,
            _ => 0x0303_0303,
        };
        self.display_mask(0x61_c12c + DP2_SOR * 0x800, 0x1f1f_1f1f, data)?;
        let mut sink = [0u8; 1];
        self.dpcd_read(0x102, &mut sink)?;
        sink[0] = (sink[0] & !0x0f) | pattern;
        if pattern != 0 {
            sink[0] |= 0x20;
        } else {
            sink[0] &= !0x20;
        }
        self.dpcd_write(0x102, &sink)
    }

    /// Route the DP-2 pad to SOR0 link B, power SOR0, wait for the sink and
    /// put it in D0 (`nvkm_outp_route`, `nv50_sor_power`, DP_SET_POWER).
    /// Returns the sink's DPCD receiver capabilities. Notes 0x4c470407/8 the
    /// route words before, 0x4c470409 caps read attempts, 0x4c470401 DPCD 0..3.
    fn gp107_dp_prepare(&self) -> Result<[u8; 16], (u32, i32)> {
        let pad = DP2_AUX * 0x50;
        self.display_mask(0xd970 + pad, 0xc003, 0x2).map_err(|e| (3, e))?;
        self.display_mask(0xd97c + pad, 0x1, 0).map_err(|e| (3, e))?;
        self.display_note(0x4c47_0407, self.reg(0x61_2308).unwrap_or(u32::MAX));
        self.display_note(0x4c47_0408, self.reg(0x61_2388).unwrap_or(u32::MAX));
        self.display_mask(0x61_2388, 0x1f, 1 << 4 | (DP2_SOR + 1)).map_err(|e| (4, e))?;
        self.sor_power_up(DP2_SOR).map_err(|e| (4, e))?;
        let mut caps = [0u8; 16];
        let mut attempts = 0u32;
        loop {
            attempts += 1;
            match self.dpcd_read(0, &mut caps) {
                Ok(()) => break,
                Err(error) if attempts >= 10 => return Err((5, error)),
                Err(_) => ScriptIo { engine: self }.delay_us(50_000),
            }
        }
        self.display_note(0x4c47_0409, attempts);
        self.display_note(0x4c47_0401, u32::from_le_bytes([caps[0], caps[1], caps[2], caps[3]]));
        let mut power = [0u8; 1];
        self.dpcd_read(0x600, &mut power).map_err(|e| (6, e))?;
        if power[0] & 7 != 1 {
            power[0] = (power[0] & !7) | 1;
            self.dpcd_write(0x600, &power).map_err(|e| (6, e))?;
        }
        Ok(caps)
    }

    /// Train DP-2 at `link` (`nvkm_dp_train`). Notes: 0x4c470402 CR tries
    /// << 16 | EQ tries, 0x4c470403 status 0x202..0x205, 0x4c470404 drive
    /// conf, 0x4c470405 script failures.
    fn gp107_dp_train(&self, rom: &[u8], out: &DpOut, caps: &[u8; 16], link: DpLink) -> Result<(), (u32, i32)> {
        let spread = if caps[3] & 1 != 0 { out.scripts[2] } else { out.scripts[3] };
        self.run_script(rom, spread, out.flags).map_err(|e| (7, e))?;
        self.run_script(rom, out.scripts[0], out.flags).map_err(|e| (8, e))?;
        let mut cmp = out.lnkcmp;
        while cmp != 0 && link.bw < u32::from(rom8(rom, cmp).map_err(|e| (9, e))?) {
            cmp += 3;
        }
        if cmp != 0 {
            let script = rom16(rom, cmp + 1).map_err(|e| (9, e))? as u16;
            self.run_script(rom, script, out.flags).map_err(|e| (9, e))?;
        }
        let soff = DP2_SOR * 0x800;
        let loff = soff + 0x80;
        let lane_mask = (1u32 << link.lanes) - 1;
        let ef = if link.enhanced_framing { 0x4000 } else { 0 };
        self.display_mask(0x61_2300 + soff, 0x007c_0000, link.bw << 18).map_err(|e| (10, e))?;
        self.display_mask(0x61_c10c + loff, 0x401f_4000, lane_mask << 16 | ef).map_err(|e| (10, e))?;
        self.display_mask(0x61_c130 + loff, 0xf, lane_mask).map_err(|e| (11, e))?;
        self.display_mask(0x61_c034 + soff, 0x8000_0000, 0x8000_0000).map_err(|e| (11, e))?;
        self.display_wait(0x61_c034 + soff, 0x8000_0000, 0, 2000).map_err(|e| (11, e))?;
        let lanes_set = link.lanes as u8 | if link.enhanced_framing { 0x80 } else { 0 };
        self.dpcd_write(0x100, &[link.bw as u8, lanes_set]).map_err(|e| (12, e))?;
        let interval = u32::from(caps[0x0e] & 0x7f) * 4000;
        let mut stat = [0u8; 6];
        let mut conf = [0u8; 4];
        self.dp_pattern(1).map_err(|e| (13, e))?;
        let mut cr_tries = 0;
        let mut voltage = conf[0] & 3;
        let cr_done = loop {
            self.dp_drive(rom, out, link.lanes, &stat, &mut conf).map_err(|e| (14, e))?;
            self.dp_sense(&mut stat, if interval != 0 { interval } else { 100 }).map_err(|e| (15, e))?;
            let mut done = true;
            let mut abort = false;
            for lane in 0..link.lanes as usize {
                if (stat[lane >> 1] >> ((lane & 1) * 4)) & 1 == 0 {
                    done = false;
                    abort = conf[lane] & 0x04 != 0;
                    break;
                }
            }
            if conf[0] & 3 != voltage {
                voltage = conf[0] & 3;
                cr_tries = 0;
            }
            cr_tries += 1;
            if done || abort || cr_tries >= 5 {
                break done;
            }
        };
        let mut eq_tries = 0;
        let mut eq_done = false;
        if cr_done {
            let tps3 = caps[0] >= 0x12 && caps[2] & 0x40 != 0;
            self.dp_pattern(if tps3 { 3 } else { 2 }).map_err(|e| (16, e))?;
            loop {
                if eq_tries != 0 {
                    self.dp_drive(rom, out, link.lanes, &stat, &mut conf).map_err(|e| (17, e))?;
                }
                self.dp_sense(&mut stat, if interval != 0 { interval } else { 400 }).map_err(|e| (18, e))?;
                eq_done = stat[2] & 1 != 0;
                let mut cr_ok = true;
                for lane in 0..link.lanes as usize {
                    let state = (stat[lane >> 1] >> ((lane & 1) * 4)) & 0xf;
                    if state & 1 == 0 {
                        cr_ok = false;
                    }
                    if state & 0x6 != 0x6 {
                        eq_done = false;
                    }
                }
                eq_tries += 1;
                if eq_done || !cr_ok || eq_tries > 5 {
                    break;
                }
            }
        }
        let _ = self.dp_pattern(0);
        let _ = self.run_script(rom, out.scripts[1], out.flags);
        self.display_note(0x4c47_0402, cr_tries << 16 | eq_tries);
        self.display_note(0x4c47_0403, u32::from_le_bytes([stat[0], stat[1], stat[2], stat[3]]));
        self.display_note(0x4c47_0404, u32::from_le_bytes(conf));
        if eq_done { Ok(()) } else { Err((19, -5)) }
    }
}

// ---------------------------------------------------------------------------
// Mode set on head 0 -> SOR0 link B (DP-2) from the monitor's preferred EDID
// timing, scanning out a pitch-linear A8R8G8B8 core surface. Methods: nouveau
// dispnv50 head907d/head917d/core907d/sor907d (cl907d.h/cl917d.h);
// supervisor: gf119_disp_super, nv50_disp_super_2_1/2_2/3_0 and the IED
// table lookup of nv50_disp_super_ied_on (bios/disp.c). Values from
// nv_rs_core::gpu::gp107_display_mode (EDID, PLL table, DP math). The state
// goes in five UPDATEs: timing, SOR attach, layer defaults, viewport, core
// surface (one combined UPDATE raised exception 0x0a, 2026-12-06).

unsafe extern "C" {
    fn nv_rs_pci_bar0_fill32(pci: *mut c_void, offset: u64, value: u32, count: u32) -> i32;
}

const VRAM_HANDLE: u32 = 0xf000_0001; // NV50_DISP_HANDLE_VRAM
const VRAM_CTXDMA_OFFSET: u32 = 0x1020;
const DP_B: u32 = 9; // SOR protocol DP link B
const VPLL0_KIND: u8 = 0x80;

/// IED output scripts and the clock-indexed OnInt2/OnInt3 script for head 0
/// on DP-2 (`nv50_disp_super_iedt`, `nvbios_ocfg_match`, `nvbios_oclk_match`).
fn ied_scripts(rom: &[u8], khz: u32) -> Result<(u16, u16), i32> {
    let table = rom16(rom, bit_entry(rom, b'U')?)?;
    let (hdr, len, cnt, sub) = (
        usize::from(rom8(rom, table + 1)?),
        usize::from(rom8(rom, table + 2)?),
        usize::from(rom8(rom, table + 3)?),
        usize::from(rom8(rom, table + 4)?),
    );
    let mask = 0x100 | (u32::from(DP2_LINK).trailing_zeros() + 1) << 6 | 1; // head 0, ffs(link), OR mask
    for index in 0..cnt {
        let data = rom16(rom, table + hdr + index * len)?;
        if data == 0 || rom16(rom, data)? as u16 != DP2_HASHT {
            continue;
        }
        let entry_mask = rom16(rom, data + 2)? as u32 | (rom16(rom, data + 4)? as u32) << 16;
        if entry_mask & mask != mask {
            continue;
        }
        let ocfg_count = usize::from(rom8(rom, data + 5)?);
        for o in 0..ocfg_count {
            let ocfg = data + sub + o * 6;
            let proto = rom8(rom, ocfg)?;
            let flags = rom16(rom, ocfg + 1)?;
            if (proto as u32 != DP_B && proto != 0xff) || flags & 0xff != 0 {
                continue;
            }
            let clock_script = |list: usize| -> Result<u16, i32> {
                let mut at = list;
                for _ in 0..16 {
                    if at == 0 {
                        break;
                    }
                    if khz / 10 >= rom16(rom, at)? as u32 {
                        return Ok(rom16(rom, at + 2)? as u16);
                    }
                    at += 4;
                }
                Ok(0)
            };
            return Ok((clock_script(rom16(rom, ocfg + 2)?)?, clock_script(rom16(rom, ocfg + 4)?)?));
        }
    }
    Err(-2)
}

/// The IED output entry's own scripts for head 0 on DP-2: [0] (unused
/// here), [1] OffInt1, [2] OffInt2 (`nvbios_outp_parse`).
fn ied_output_scripts(rom: &[u8]) -> Result<[u16; 3], i32> {
    let table = rom16(rom, bit_entry(rom, b'U')?)?;
    let (hdr, len, cnt, sub) = (
        usize::from(rom8(rom, table + 1)?),
        usize::from(rom8(rom, table + 2)?),
        usize::from(rom8(rom, table + 3)?),
        usize::from(rom8(rom, table + 4)?),
    );
    let mask = 0x100 | (u32::from(DP2_LINK).trailing_zeros() + 1) << 6 | 1;
    for index in 0..cnt {
        let data = rom16(rom, table + hdr + index * len)?;
        if data == 0 || rom16(rom, data)? as u16 != DP2_HASHT {
            continue;
        }
        let entry_mask = rom16(rom, data + 2)? as u32 | (rom16(rom, data + 4)? as u32) << 16;
        if entry_mask & mask != mask {
            continue;
        }
        let third = if sub >= 0x0c { rom16(rom, data + 0x0a)? as u16 } else { 0 };
        return Ok([rom16(rom, data + 6)? as u16, rom16(rom, data + 8)? as u16, third]);
    }
    Err(-2)
}

/// A mode set request: timing, link and the scanout surface.
#[derive(Clone, Copy)]
struct ModeRequest {
    timing: Timing,
    raster: Raster,
    link: DpLink,
    fb: u64,
    pitch: u32,
}

impl LiveEngine {
    /// Fill `height` rows of `pitch` bytes at `fb` with four horizontal bands:
    /// red, green, blue, white.
    fn gp107_fill_pattern(&self, fb: u64, pitch: u32, height: u32) -> Result<(), i32> {
        const BANDS: [u32; 4] = [0x00ff_0000, 0x0000_ff00, 0x0000_00ff, 0x00ff_ffff];
        let band_bytes = u64::from(pitch) * u64::from(height / 4);
        self.with_gp107_pramin(|| {
            for (band, color) in BANDS.iter().enumerate() {
                let mut address = fb + band as u64 * band_bytes;
                let end = address + band_bytes;
                while address < end {
                    let window_end = ((address >> 16) + 1) << 16;
                    let chunk = window_end.min(end) - address;
                    let offset = self.select_gp107_pramin(address)?;
                    let status = unsafe { nv_rs_pci_bar0_fill32(self.pci, offset, *color, (chunk / 4) as u32) };
                    if status != 0 {
                        return Err(status);
                    }
                    address += chunk;
                }
            }
            Ok(())
        })
    }

    /// Supervisor stage work for head 0 (`gf119_disp_super`): OffInt1/OffInt2
    /// for an armed SOR0 (`nv50_disp_super_ied_off`), VPLL at 2.1, and at
    /// 2.2/3.0 OnInt2/OnInt3 plus DP config when SOR0 is attached in the
    /// assembly state (`nv50_disp_super_ior_asy`; `gf119_sor_state`: armed
    /// 0x640200, assembly 0x660200, owner mask in bits 3:0).
    fn gp107_supervise(&self, rom: &[u8], dp_flags: u8, req: &ModeRequest, stage: u32, heads: u32) -> Result<(), i32> {
        let khz = req.timing.clock_khz;
        let modeset = heads & 0x0000_1000 != 0;
        let armed = self.reg(0x64_0200 + DP2_SOR * 0x20)? & 1 != 0;
        let attaching = self.reg(0x66_0200 + DP2_SOR * 0x20)? & 1 != 0;
        let ied = ied_output_scripts(rom)?;
        match stage {
            1 if modeset && armed => self.run_script(rom, ied[1], dp_flags)?,
            2 => {
                if modeset && armed {
                    self.run_script(rom, ied[2], dp_flags)?;
                }
                if heads & 0x0001_0000 != 0 && khz != 0 {
                    // nv50_disp_super_2_1: independent of the output.
                    // 2.1: pixel clock (gf100_devinit_pll_set on VPLL0).
                    let limits = pll_limits(rom, VPLL0_KIND).ok_or(-2)?;
                    let pll = gt215_pll(&limits, khz).ok_or(-34)?;
                    let (coeff, fraction) = pll.words();
                    self.display_note(0x4c47_041c, coeff);
                    self.display_mask(limits.register + 0x0c, 0, 0x100)?;
                    self.write_pascal_register(u64::from(limits.register + 0x04), coeff)?;
                    self.write_pascal_register(u64::from(limits.register + 0x10), fraction)?;
                }
                if modeset && attaching {
                    // 2.2: OnInt2, RG clock divider, DP config, SOR clock.
                    let (on2, _) = ied_scripts(rom, khz)?;
                    self.display_note(0x4c47_041d, u32::from(on2));
                    self.run_script(rom, on2, dp_flags)?;
                    self.display_mask(0x61_2200, 0xf, 0)?;
                    let (h, v) = req.link.blank_symbols(&req.raster, khz);
                    self.display_mask(0x61_6620, 0xffff, h)?;
                    self.display_mask(0x61_6624, 0x00ff_ffff, v)?;
                    let watermark = req.link.watermark(khz, 24) & 0x3f;
                    self.display_mask(0x61_6610, 0x0800_003f, 0x0800_0000 | watermark)?;
                    self.display_mask(0x61_2300 + DP2_SOR * 0x800, 0x707, 0)?;
                }
            }
            3 if modeset && attaching => {
                let (_, on3) = ied_scripts(rom, khz)?;
                self.run_script(rom, on3, dp_flags)?;
            }
            _ => {}
        }
        Ok(())
    }

    /// Push `methods` plus an UPDATE with the completion notifier, service
    /// supervisor stages until it completes. Returns 1 completed, 2
    /// exception (acknowledged), 3 timeout. Notes 0x4c470412 group << 28 |
    /// stage << 24 | head mask, 0x4c47041a/b exception reason and method.
    fn gp107_core_update(&mut self, rom: &[u8], dp_flags: u8, req: &ModeRequest, group: u32, methods: &[u32]) -> Result<u32, (u32, i32)> {
        let (_, push, sync, mut put) = self.gp107_display_core_state.ok_or((5, -19))?;
        self.write_gp107_pramin_words(sync, &[0]).map_err(|e| (5, e))?;
        self.gp107_core_push(push, &mut put, methods).map_err(|e| (6, e))?;
        self.gp107_core_push(push, &mut put, &[method(SET_NOTIFIER_CONTROL, 1), NOTIFY_ENABLE, method(UPDATE, 2), 0, 0])
            .map_err(|e| (6, e))?;
        if let Some(state) = self.gp107_display_core_state.as_mut() {
            state.3 = put;
        }
        let mut clock = LinuxClock;
        let start = clock.monotonic_ns();
        loop {
            let pending = self.reg(0x61_00ac).map_err(|e| (7, e))? & 7;
            if pending != 0 {
                self.write_pascal_register(0x61_00ac, pending).map_err(|e| (7, e))?;
                let heads = self.reg(0x61_01d4).map_err(|e| (7, e))?;
                let stage = if pending & 1 != 0 { 1 } else if pending & 2 != 0 { 2 } else { 3 };
                self.display_note(0x4c47_0412, group << 28 | stage << 24 | (heads & 0x00ff_ffff));
                self.gp107_supervise(rom, dp_flags, req, stage, heads).map_err(|e| (8 + stage, e))?;
                for head in 0..4u32 {
                    self.write_pascal_register(u64::from(0x61_01d4 + head * 0x800), 0).map_err(|e| (7, e))?;
                }
                self.write_pascal_register(0x61_01d0, 0x8000_0000).map_err(|e| (7, e))?;
            }
            if self.pramin_read32_checked(sync).unwrap_or(0) & 1 != 0 {
                return Ok(1);
            }
            if self.reg(0x61_0088).map_err(|e| (7, e))? & 2 != 0 {
                self.display_note(0x4c47_041a, self.reg(0x61_11f8).unwrap_or(u32::MAX));
                self.display_note(0x4c47_041b, self.reg(0x61_11f0).unwrap_or(u32::MAX));
                self.write_pascal_register(0x61_009c, 1).map_err(|e| (7, e))?;
                self.write_pascal_register(0x61_11f0, 0x9000_0000).map_err(|e| (7, e))?;
                return Ok(2);
            }
            if clock.monotonic_ns().wrapping_sub(start) >= 3_000_000_000 {
                return Ok(3);
            }
            // An UPDATE completes at the next vblank (up to a frame); sleep
            // instead of spinning. Commits run in process context (the ACPI
            // VBIOS read on the same path sleeps too).
            unsafe { nv_rs_os_sleep_us(100) };
        }
    }

    /// Program head 0 -> SOR0 link B for `req` (five ordered UPDATEs).
    /// Notes 0x4c470419 group << 24 | outcome.
    fn gp107_set_mode(&mut self, rom: &[u8], dp_flags: u8, req: &ModeRequest) -> Result<(), (u32, i32)> {
        let t = &req.timing;
        let r = &req.raster;
        let h = 0u32; // head 0 method offset (0x300 per head)
        let resource = 5 << 6 | u32::from(!t.hsync_positive) << 3 | u32::from(!t.vsync_positive) << 4;
        let hz = t.clock_khz * 1000;
        let size = t.hactive | t.vactive << 16;
        let timing: &[u32] = &[
            method(0x404 + h, 2), resource, 0x31ec_6000,
            method(0x410 + h, 6), 0,
            r.h_total | r.v_total << 16,
            r.h_sync_end | r.v_sync_end << 16,
            r.h_blank_end | r.v_blank_end << 16,
            r.h_blank_start | r.v_blank_start << 16,
            1,
            method(0x42c + h, 1), 0,
            method(0x450 + h, 3), hz, 2 << 20, hz,
        ];
        let output: &[u32] = &[method(0x200, 1), 1 | DP_B << 8];
        let layers: &[u32] = &[
            method(0x448 + h, 1), 0,
            method(0x45c + h, 1), 0,
            method(0x480 + h, 1), 1 << 24 | 1 << 26,
            method(0x48c + h, 1), 0,
            method(0x4a0 + h, 1), 0,
            method(0x4d0 + h, 2), 0, 1 << 8,
        ];
        let view: &[u32] = &[
            method(0x494 + h, 2), 0, 0x400 << 8,
            method(0x4b0 + h, 1), 0,
            method(0x4b8 + h, 1), size,
            method(0x4c0 + h, 3), size, size, size,
        ];
        let surface: &[u32] = &[
            method(0x460 + h, 1), (req.fb >> 8) as u32,
            method(0x468 + h, 4), size, (req.pitch >> 8) << 8 | 1 << 24, 0xcf << 8, VRAM_HANDLE,
        ];
        for (index, methods) in [timing, output, layers, view, surface].iter().enumerate() {
            let group = index as u32 + 1;
            let outcome = self.gp107_core_update(rom, dp_flags, req, group, methods)?;
            self.display_note(0x4c47_0419, group << 24 | outcome);
            if outcome != 1 {
                return Err((12, -5));
            }
        }
        Ok(())
    }

    /// Show a test pattern on DP-2 from the monitor's own data: prepare the
    /// output, read the EDID, take the preferred timing, choose the link,
    /// train, mode-set, hold 10 s. Notes: 0x4c470410 step << 24 | errno,
    /// 0x4c470411 framebuffer >> 8, 0x4c470413 preferred pixel clock kHz,
    /// 0x4c470414 hactive << 16 | vactive, 0x4c470415 link bw << 8 | lanes,
    /// 0x4c470416 result (1 shown), 0x4c470406 link trained.
    #[inline(never)]
    pub(super) fn gp107_display_show(&mut self) {
        match self.gp107_display_show_inner() {
            Ok(()) => {
                self.display_note(0x4c47_0416, 1);
                ScriptIo { engine: self }.delay_us(10_000_000);
            }
            Err((step, error)) => {
                self.display_note(0x4c47_0410, step << 24 | (error.unsigned_abs() & 0xffff));
                self.display_note(0x4c47_0416, 0);
            }
        }
    }

    fn gp107_display_show_inner(&mut self) -> Result<(), (u32, i32)> {
        let rom_buf = crate::devinit_bringup::AcpiRom::read(self.pci, 0x1c8c).map_err(|e| (1, e))?;
        let rom = rom_buf.bytes();
        let out = dp_output(rom).map_err(|e| (2, e))?;
        let caps = self.gp107_dp_prepare()?;
        let mut edid = [0u8; 128];
        self.edid_read(&mut edid).map_err(|e| (20, e))?;
        let timing = Timing::preferred(&edid).ok_or((21, -22))?;
        let raster = Raster::from_timing(&timing).ok_or((21, -22))?;
        self.display_note(0x4c47_0413, timing.clock_khz);
        self.display_note(0x4c47_0414, timing.hactive << 16 | timing.vactive);
        // HBR3 link training is untested on this board (Nouveau lost the
        // Dell's 4K@100 at HBR3); stay at HBR2 or below.
        let max_bw = u32::from(caps[1]).min(0x14);
        let lanes = u32::from(caps[2] & 0x1f);
        let ef = caps[2] & 0x80 != 0;
        let link = DpLink::choose(max_bw, lanes, ef, timing.clock_khz, 24).ok_or((22, -34))?;
        self.display_note(0x4c47_0415, link.bw << 8 | link.lanes);
        match self.gp107_dp_train(rom, &out, &caps, link) {
            Ok(()) => self.display_note(0x4c47_0406, 1),
            Err(error) => {
                self.display_note(0x4c47_0406, 0);
                return Err(error);
            }
        }
        let pitch = (timing.hactive * 4 + 0xff) & !0xff;
        let fb_bytes = u64::from(pitch) * u64::from(timing.vactive);
        let fb = self.alloc_vram(fb_bytes, 0x1_0000).ok_or((23, -12))?;
        self.display_note(0x4c47_0411, (fb >> 8) as u32);
        self.gp107_fill_pattern(fb, pitch, timing.vactive).map_err(|e| (24, e))?;
        // Context DMA over VRAM up to the end of the framebuffer.
        let (inst, ..) = self.gp107_display_core_state.ok_or((25, -19))?;
        let object = [0x9, 0, ((fb + fb_bytes - 1) >> 8) as u32, 0, 0, 0];
        self.write_gp107_pramin_words(inst + u64::from(VRAM_CTXDMA_OFFSET), &object).map_err(|e| (25, e))?;
        let slot = ramht_hash(CORE_CHID, VRAM_HANDLE);
        let context = CORE_CHID << 27 | 1 | VRAM_CTXDMA_OFFSET << 9;
        self.write_gp107_pramin_words(inst + u64::from(slot) * 8, &[VRAM_HANDLE, context]).map_err(|e| (25, e))?;
        self.flush_pascal_bar1().map_err(|e| (25, e))?;
        let req = ModeRequest { timing, raster, link, fb, pitch };
        self.gp107_set_mode(rom, out.flags, &req)
    }
}

// ---------------------------------------------------------------------------
// Persistent display for the KMS layer (nvidia_rs_modeset.ko): the engine and
// core channel are brought up once and kept; commits mode-set DP-2 or flip
// the scanout surface; disable detaches the SOR.

/// A mode from the KMS layer (DRM display mode in kHz and pixels).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Gp107DispMode {
    pub pixel_clock_khz: u32,
    pub hdisplay: u32,
    pub hsync_start: u32,
    pub hsync_end: u32,
    pub htotal: u32,
    pub vdisplay: u32,
    pub vsync_start: u32,
    pub vsync_end: u32,
    pub vtotal: u32,
    /// bit 0 positive hsync, bit 1 positive vsync.
    pub flags: u32,
}

/// What is on screen now (head 0 on DP-2).
#[derive(Clone, Copy)]
pub(super) struct Gp107Scanout {
    mode: Gp107DispMode,
    link: DpLink,
    fb: u64,
    pitch: u32,
}

impl LiveEngine {
    /// Bring the display engine and core channel up once (no teardown).
    fn gp107_display_ensure(&mut self) -> Result<(), i32> {
        if self.gp107_display_core_state.is_some() {
            return Ok(());
        }
        self.gp107_display_core().map_err(|(step, error)| {
            self.display_note(0x4c47_03f0, step << 24 | (error.unsigned_abs() & 0xffff));
            error
        })?;
        // Context DMA over all of VRAM for scanout from any GEM buffer.
        let usable = nv_rs_core::mmu::vram::read_usable_bytes(|reg| self.read_pci_checked(u64::from(reg)).ok_or(-5))?;
        let (inst, ..) = self.gp107_display_core_state.ok_or(-19)?;
        let object = [0x9, 0, ((usable - 1) >> 8) as u32, 0, 0, 0];
        self.write_gp107_pramin_words(inst + u64::from(VRAM_CTXDMA_OFFSET), &object)?;
        let slot = ramht_hash(CORE_CHID, VRAM_HANDLE);
        let context = CORE_CHID << 27 | 1 | VRAM_CTXDMA_OFFSET << 9;
        self.write_gp107_pramin_words(inst + u64::from(slot) * 8, &[VRAM_HANDLE, context])?;
        self.flush_pascal_bar1()
    }

    /// Bit 0: a sink answers on DP-2 (AUX 6).
    pub(crate) fn gp107_display_connected(&mut self) -> u32 {
        if self.gp107_display_ensure().is_err() {
            return 0;
        }
        let pad = DP2_AUX * 0x50;
        if self.display_mask(0xd970 + pad, 0xc003, 0x2).is_err() || self.display_mask(0xd97c + pad, 0x1, 0).is_err() {
            return 0;
        }
        u32::from(self.reg(0xd958 + pad).is_ok_and(|stat| stat & 0x1000_0000 != 0))
    }

    /// EDID of the DP-2 sink: the base block and every extension block it
    /// announces (byte 126), up to 7 and as many as fit in `out`; returns the
    /// number of bytes. DRM drops the whole EDID when an announced extension
    /// is missing (the Dell P2725QE announces two).
    pub(crate) fn gp107_display_edid(&mut self, out: &mut [u8]) -> Result<usize, i32> {
        self.gp107_display_ensure()?;
        // Route, SOR power and sink D0 first: a hub coming out of power
        // save may not pass DDC through otherwise. Note 0x4c47041e errno.
        let result: Result<usize, i32> = (|| {
            self.gp107_dp_prepare().map_err(|(_, e)| e)?;
            let mut block = [0u8; 128];
            self.edid_read(&mut block)?;
            for (i, byte) in block.iter().enumerate() {
                out[i] = core::hint::black_box(*byte);
            }
            let blocks = 1 + usize::from(block[126]).min(7).min(out.len() / 128 - 1);
            for index in 1..blocks {
                self.edid_read_block(index as u8, &mut block)?;
                for (i, byte) in block.iter().enumerate() {
                    out[index * 128 + i] = core::hint::black_box(*byte);
                }
            }
            Ok(blocks * 128)
        })();
        match result {
            Err(error) => self.display_note(0x4c47_041e, error.unsigned_abs()),
            Ok(len) => self.display_note(0x4c47_041f, len as u32),
        }
        result
    }

    /// Show `fb` (pitch-linear A8R8G8B8 in VRAM) on DP-2 with `mode`, or turn
    /// the output off when `mode` is `None`. Same mode and link: flip only.
    /// The VBIOS is read through ACPI once and kept (a `_ROM` read per flip
    /// cost tens of ACPI calls).
    pub(crate) fn gp107_display_commit(&mut self, mode: Option<&Gp107DispMode>, fb: u64, pitch: u32) -> Result<(), i32> {
        self.gp107_display_ensure()?;
        let rom = match self.gp107_rom.take() {
            Some(rom) => rom,
            None => crate::devinit_bringup::AcpiRom::read(self.pci, 0x1c8c)?,
        };
        let result = self.gp107_display_commit_rom(rom.bytes(), mode, fb, pitch);
        self.gp107_rom = Some(rom);
        result
    }

    fn gp107_display_commit_rom(&mut self, rom: &[u8], mode: Option<&Gp107DispMode>, fb: u64, pitch: u32) -> Result<(), i32> {
        let Some(mode) = mode else {
            return self.gp107_display_off(rom);
        };
        let timing = Timing {
            clock_khz: mode.pixel_clock_khz,
            hactive: mode.hdisplay,
            hsync_start: mode.hsync_start,
            hsync_end: mode.hsync_end,
            htotal: mode.htotal,
            vactive: mode.vdisplay,
            vsync_start: mode.vsync_start,
            vsync_end: mode.vsync_end,
            vtotal: mode.vtotal,
            hsync_positive: mode.flags & 1 != 0,
            vsync_positive: mode.flags & 2 != 0,
            interlaced: false,
        };
        let raster = Raster::from_timing(&timing).ok_or(-22)?;
        let out = dp_output(rom)?;
        if let Some(current) = self.gp107_scanout {
            if current.mode.pixel_clock_khz == mode.pixel_clock_khz
                && current.mode.hdisplay == mode.hdisplay
                && current.mode.vdisplay == mode.vdisplay
                && current.mode.htotal == mode.htotal
                && current.mode.vtotal == mode.vtotal
            {
                let req = ModeRequest { timing, raster, link: current.link, fb, pitch };
                let size = mode.hdisplay | mode.vdisplay << 16;
                let surface = [
                    method(0x460, 1), (fb >> 8) as u32,
                    method(0x468, 4), size, (pitch >> 8) << 8 | 1 << 24, 0xcf << 8, VRAM_HANDLE,
                ];
                let outcome = self.gp107_core_update(rom, out.flags, &req, 6, &surface).map_err(|(_, e)| e)?;
                if outcome != 1 {
                    return Err(-5);
                }
                self.gp107_scanout = Some(Gp107Scanout { fb, pitch, ..current });
                return Ok(());
            }
            self.gp107_display_off(rom)?;
        }
        let caps = self.gp107_dp_prepare().map_err(|(_, e)| e)?;
        // HBR3 link training is untested on this board (Nouveau lost the
        // Dell's 4K@100 at HBR3); stay at HBR2 or below.
        let max_bw = u32::from(caps[1]).min(0x14);
        let lanes = u32::from(caps[2] & 0x1f);
        let link = DpLink::choose(max_bw, lanes, caps[2] & 0x80 != 0, timing.clock_khz, 24).ok_or(-34)?;
        self.gp107_dp_train(rom, &out, &caps, link).map_err(|(_, e)| e)?;
        let req = ModeRequest { timing, raster, link, fb, pitch };
        self.gp107_set_mode(rom, out.flags, &req).map_err(|(_, e)| e)?;
        self.gp107_scanout = Some(Gp107Scanout { mode: *mode, link, fb, pitch });
        self.gp107_sample_scanout(fb, pitch, mode.vdisplay);
        Ok(())
    }

    /// Diagnostic: what the display engine reads. Notes 0x4c470420 the VRAM
    /// address >> 8, then 0x4c470421 four words each at the start, the
    /// middle row and the last row of the surface (via PRAMIN).
    fn gp107_sample_scanout(&self, fb: u64, pitch: u32, height: u32) {
        self.display_note(0x4c47_0420, (fb >> 8) as u32);
        for row in [0, height / 2, height.saturating_sub(1)] {
            for word in 0..4u64 {
                let address = fb + u64::from(row) * u64::from(pitch) + word * 4 * 97;
                self.display_note(0x4c47_0421, self.pramin_read32_checked(address).unwrap_or(0xdead_dead));
            }
        }
    }

    /// Detach SOR0 from head 0 and stop the head (an UPDATE with the SOR
    /// owner cleared and the core surface dropped), then DisableLT.
    fn gp107_display_off(&mut self, rom: &[u8]) -> Result<(), i32> {
        let Some(current) = self.gp107_scanout.take() else {
            return Ok(());
        };
        let out = dp_output(rom)?;
        let timing = Timing {
            clock_khz: current.mode.pixel_clock_khz,
            hactive: current.mode.hdisplay,
            hsync_start: current.mode.hsync_start,
            hsync_end: current.mode.hsync_end,
            htotal: current.mode.htotal,
            vactive: current.mode.vdisplay,
            vsync_start: current.mode.vsync_start,
            vsync_end: current.mode.vsync_end,
            vtotal: current.mode.vtotal,
            hsync_positive: current.mode.flags & 1 != 0,
            vsync_positive: current.mode.flags & 2 != 0,
            interlaced: false,
        };
        let raster = Raster::from_timing(&timing).ok_or(-22)?;
        let req = ModeRequest { timing, raster, link: current.link, fb: current.fb, pitch: current.pitch };
        let off = [method(0x200, 1), 0, method(0x474, 1), 0];
        let outcome = self.gp107_core_update(rom, out.flags, &req, 7, &off).map_err(|(_, e)| e)?;
        let _ = self.run_script(rom, out.scripts[4], out.flags);
        if outcome == 1 { Ok(()) } else { Err(-5) }
    }
}
