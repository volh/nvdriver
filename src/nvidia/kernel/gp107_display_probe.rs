//! GP107 display, milestone 1: a read-only probe of the DisplayPort sinks over AUX.
//!
//! Evidence class: nouveau (MIT), the driver that runs this board's displays today:
//! `nvkm/subdev/i2c/auxgm200.c` (transaction), `padgm200.c` (pad mode), `gm200.c`
//! (auto-DPCD) and `bios/i2c.c` (CCB 4.1 decode). Not derived from the 580 binary.
//! Board map from this laptop's VBIOS (DCB 4.1 and CCB, 2026-12-06): DP-1 (SOR0 link A)
//! AUX 5, DP-2 (SOR0 link B, the Thunderbolt dock) AUX 6, eDP (SOR1 link B) AUX 1.
//! The probe only reads DPCD; it writes nothing to the sink.

use core::ffi::c_void;

use crate::{clock::LinuxClock, devinit_bringup::HeapBuf, gpu::LockedGpuRegisters};

/// Byte copy without a `memcpy` call (the kernel object refuses GOT relocations).
fn copy_bytes(dst: &mut [u8], src: &[u8]) {
    let mut i = 0;
    while i < dst.len() && i < src.len() {
        dst[i] = core::hint::black_box(src[i]);
        i += 1;
    }
}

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
const DATA_OUT: u32 = 0x00d930;
const NATIVE_WRITE: u32 = 8;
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

    /// One native AUX write of `data[..len]` (1..=16 bytes) at DPCD `address`.
    fn native_write(&mut self, address: u32, data: &[u8]) -> Result<u32, i32> {
        let len = data.len() as u32;
        if len == 0 || len > 16 {
            return Err(-22);
        }
        let mut words = [0u32; 4];
        for (index, byte) in data.iter().enumerate() {
            words[index / 4] |= u32::from(*byte) << (index % 4 * 8);
        }
        self.acquire()?;
        let result = (|| {
            if self.read(STAT)? & SINK_PRESENT == 0 {
                return Err(-6);
            }
            self.mask(AUTO_DPCD, 0x0001_0000, 0)?;
            for (index, word) in words.iter().enumerate() {
                self.write(DATA_OUT + index as u32 * 4, *word)?;
            }
            self.transact(NATIVE_WRITE, address, len).map(|stat| (stat & 0x000f_0000) >> 16)
        })();
        let _ = self.mask(AUTO_DPCD, 0x0001_0000, 0x0001_0000);
        self.release();
        result
    }

    /// The request loop of `gm200_i2c_aux_xfer`; returns the final stat.
    fn transact(&mut self, kind: u32, address: u32, len: u32) -> Result<u32, i32> {
        let ctrl = (self.read(CTRL)? & !0x0001_f1ff) | kind << 12 | (len - 1);
        self.write(ADDR, address)?;
        let mut retries = 0;
        loop {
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
            return Ok(stat);
        }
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
        let stat = self.transact(NATIVE_READ, address, len)?;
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

// MST sideband messaging (format from the DRM DP MST helper, MIT:
// drm_dp_encode_sideband_msg_hdr, drm_dp_msg_header_crc4, drm_dp_msg_data_crc4,
// REMOTE_I2C_READ encoding). DPCD addresses from the DisplayPort 1.2 layout.
const DPCD_MSTM_CTRL: u32 = 0x111;
const DPCD_DOWN_REQ: u32 = 0x1000;
const DPCD_DOWN_REP: u32 = 0x1400;
const DPCD_ESI0: u32 = 0x2003;
const DOWN_REP_MSG_RDY: u8 = 0x10;
const REMOTE_I2C_READ: u8 = 0x22;

fn header_crc4(data: &[u8], nibbles: usize) -> u8 {
    let mut remainder: u8 = 0;
    for bit in 0..nibbles * 4 {
        remainder = remainder << 1 | (data[bit / 8] >> (7 - bit % 8)) & 1;
        if remainder & 0x10 != 0 {
            remainder ^= 0x13;
        }
    }
    for _ in 0..4 {
        remainder <<= 1;
        if remainder & 0x10 != 0 {
            remainder ^= 0x13;
        }
    }
    remainder & 0xf
}

fn body_crc8(data: &[u8]) -> u8 {
    let mut remainder: u16 = 0;
    for bit in 0..data.len() * 8 {
        remainder = remainder << 1 | u16::from(data[bit / 8] >> (7 - bit % 8)) & 1;
        if remainder & 0x100 != 0 {
            remainder ^= 0xd5;
        }
    }
    for _ in 0..8 {
        remainder <<= 1;
        if remainder & 0x100 != 0 {
            remainder ^= 0xd5;
        }
    }
    (remainder & 0xff) as u8
}

impl Aux<'_> {
    fn dpcd_write(&mut self, address: u32, data: &[u8]) -> Result<(), i32> {
        for (index, chunk) in data.chunks(16).enumerate() {
            let reply = self.native_write(address + index as u32 * 16, chunk)?;
            if reply != 0 {
                return Err(-5);
            }
        }
        Ok(())
    }

    fn dpcd_read(&mut self, address: u32, out: &mut [u8]) -> Result<(), i32> {
        for (index, chunk) in out.chunks_mut(16).enumerate() {
            let mut data = [0u8; 16];
            let (reply, _) = self.native_read(address + index as u32 * 16, chunk.len() as u32, &mut data)?;
            if reply != 0 {
                return Err(-5);
            }
            copy_bytes(chunk, &data);
        }
        Ok(())
    }

    /// Send one single-chunk down request to the directly attached branch
    /// (LCT 1) and collect the reply bodies (without their CRCs) into `reply`.
    #[inline(never)]
    fn sideband(&mut self, body: &[u8], reply: &mut [u8]) -> Result<usize, i32> {
        let mut message_buf = HeapBuf::alloc(48).ok_or(-12)?;
        let message = message_buf.as_mut_slice();
        let msg_len = body.len() + 1;
        if msg_len > 44 {
            return Err(-22);
        }
        message[0] = 0x10; // LCT 1, LCR 0
        message[1] = msg_len as u8;
        message[2] = 0xc0; // start and end of message, sequence 0
        message[2] |= header_crc4(&message[..3], 5);
        copy_bytes(&mut message[3..3 + body.len()], body);
        message[3 + body.len()] = body_crc8(body);
        let mut esi = [0u8; 1];
        self.dpcd_read(DPCD_ESI0, &mut esi)?;
        if esi[0] & DOWN_REP_MSG_RDY != 0 {
            self.dpcd_write(DPCD_ESI0, &[DOWN_REP_MSG_RDY])?;
        }
        self.dpcd_write(DPCD_DOWN_REQ, &message[..3 + msg_len])?;
        let mut used = 0;
        for _ in 0..8 {
            let start = self.clock.monotonic_ns();
            loop {
                self.dpcd_read(DPCD_ESI0, &mut esi)?;
                if esi[0] & DOWN_REP_MSG_RDY != 0 {
                    break;
                }
                if self.clock.monotonic_ns().wrapping_sub(start) >= 500_000_000 {
                    return Err(-110);
                }
                self.delay_us(1000);
            }
            let mut chunk_buf = HeapBuf::alloc(48).ok_or(-12)?;
            let chunk = chunk_buf.as_mut_slice();
            self.dpcd_read(DPCD_DOWN_REP, &mut chunk[..16])?;
            let header = 3 + usize::from(chunk[0] >> 4) / 2;
            let length = usize::from(chunk[header - 2] & 0x3f);
            let end_of_message = chunk[header - 1] & 0x40 != 0;
            if length == 0 || header + length > 48 || header_crc4(&chunk[..header], header * 2 - 1) != chunk[header - 1] & 0xf {
                return Err(-71);
            }
            if header + length > 16 {
                self.dpcd_read(DPCD_DOWN_REP + 16, &mut chunk[16..header + length])?;
            }
            let data = &chunk[header..header + length - 1];
            if body_crc8(data) != chunk[header + length - 1] || used + data.len() > reply.len() {
                return Err(-71);
            }
            copy_bytes(&mut reply[used..used + data.len()], data);
            used += data.len();
            self.dpcd_write(DPCD_ESI0, &[DOWN_REP_MSG_RDY])?;
            if end_of_message {
                return Ok(used);
            }
        }
        Err(-71)
    }
}

/// Read the first 128 bytes of the EDID behind each output port 1..=3 of the
/// MST branch on AUX 6, with MST enabled for the duration and MSTM_CTRL
/// restored afterwards. Notes: 0x4c4703d0 port << 24 | reply length << 8 |
/// reply type, or port << 24 | 0x800000 | errno; 0x4c4703d1 the 32 EDID words;
/// 0x4c4703d8 manufacturer << 16 | product, 0x4c4703d9 preferred
/// hactive << 16 | vactive, 0x4c4703da its pixel clock in 10 kHz.
#[inline(never)]
pub(crate) fn probe_mst_edid(guard: &mut LockedGpuRegisters) {
    let pci = guard.pci_token();
    let note = |stage: u32, value: u32| unsafe { nv_rs_bringup_note(pci, stage, value) };
    let mut aux = Aux { guard, clock: LinuxClock, base: 6 * STRIDE };
    let mut mstm = [0u8; 1];
    if aux.dpcd_read(DPCD_MSTM_CTRL, &mut mstm).is_err() {
        note(0x4c47_03d0, 0x00ff_0000);
        return;
    }
    // MST_EN | UPSTREAM_IS_SRC; no UP_REQ_EN, so the hub sends no requests of its own.
    if aux.dpcd_write(DPCD_MSTM_CTRL, &[0x05]).is_err() {
        note(0x4c47_03d0, 0x00fe_0000);
        return;
    }
    for port in 1..=3u8 {
        let body = [REMOTE_I2C_READ, port << 4 | 1, 0x50, 1, 0x00, 0x00, 0x50, 128];
        let Some(mut reply_buf) = HeapBuf::alloc(192) else {
            note(0x4c47_03d0, 0x00fd_0000);
            break;
        };
        let reply = reply_buf.as_mut_slice();
        match aux.sideband(&body, reply) {
            Ok(used) => {
                note(0x4c47_03d0, u32::from(port) << 24 | (used as u32) << 8 | u32::from(reply[0]));
                if reply[0] != REMOTE_I2C_READ || used < 3 + 128 {
                    continue;
                }
                let edid = &reply[3..3 + 128];
                for word in edid.chunks(4) {
                    note(0x4c47_03d1, u32::from_le_bytes([word[0], word[1], word[2], word[3]]));
                }
                note(0x4c47_03d8, u32::from(edid[8]) << 24 | u32::from(edid[9]) << 16 | u32::from(edid[10]) | u32::from(edid[11]) << 8);
                let hactive = u32::from(edid[56]) | u32::from(edid[58] >> 4) << 8;
                let vactive = u32::from(edid[59]) | u32::from(edid[61] >> 4) << 8;
                note(0x4c47_03d9, hactive << 16 | vactive);
                note(0x4c47_03da, u32::from(edid[54]) | u32::from(edid[55]) << 8);
            }
            Err(error) => note(0x4c47_03d0, u32::from(port) << 24 | 0x0080_0000 | (error.unsigned_abs() & 0xffff)),
        }
    }
    let _ = aux.dpcd_write(DPCD_MSTM_CTRL, &mstm);
}

/// Display milestone 2a: read-only state of the display engine after
/// nvidia_rs's own bring-up (register meanings from nouveau gf119/gp102
/// disp). Notes 0x4c4703e0 index << 24 | 0, then 0x4c4703e1 the value, for:
/// 0 PMC enable 0x200, 1 head count 0x022448, 2 head/SOR masks 0x612004,
/// 3 VBIOS ownership 0x6100ac, 4 instance pointer 0x610010, 5 interrupt
/// enables 0x6100b0, 6 0x6194e8, 7 head 0 caps 0x616104, 8 SOR 0 caps
/// 0x61c000, 9 SOR 1 caps 0x61c800, then 0x10 + ctrl for channel control
/// 0x610490 + ctrl * 0x10 (ctrl 0..13).
#[inline(never)]
pub(crate) fn probe_engine(guard: &mut LockedGpuRegisters) {
    let pci = guard.pci_token();
    let note = |stage: u32, value: u32| unsafe { nv_rs_bringup_note(pci, stage, value) };
    let fixed = [
        0x000200, 0x022448, 0x612004, 0x6100ac, 0x610010, 0x6100b0, 0x6194e8, 0x616104,
        0x61c000, 0x61c800,
    ];
    for (index, register) in fixed.iter().enumerate() {
        let value = guard.read(*register).unwrap_or(0xdead_dead);
        note(0x4c47_03e0, (index as u32) << 24 | *register);
        note(0x4c47_03e1, value);
    }
    for ctrl in 0..14u32 {
        let register = 0x610490 + ctrl * 0x10;
        let value = guard.read(register).unwrap_or(0xdead_dead);
        note(0x4c47_03e0, (0x10 + ctrl) << 24 | register);
        note(0x4c47_03e1, value);
    }
}
