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

const INST_BYTES: u64 = 0x1_0000;
const RAMHT_BITS: u32 = 9; // 0x1000 bytes / 8 = 0x200 entries
const SYNC_CTXDMA_OFFSET: u32 = 0x1000; // first object after the RAMHT
const SYNC_HANDLE: u32 = 0xf000_0000; // NV50_DISP_HANDLE_SYNCBUF
const CORE_CHID: u32 = 0;

const CORE_CTRL: u32 = 0x61_0490;
const CORE_USER_PUT: u32 = 0x64_0000;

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
    fn gp107_core_push(&self, push: u64, put: &mut u32, words: &[u32]) -> Result<(), i32> {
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
        let push = self.alloc_vram(0x1000, 0x1000).ok_or((1, -12))?;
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
        done.map(|_| ()).map_err(|e| (9, e))
    }
}
