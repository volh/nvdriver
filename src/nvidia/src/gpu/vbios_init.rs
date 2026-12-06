//! VBIOS init-script interpreter for display scripts (DP Info table and the
//! supervisor's IED scripts), limited to the opcodes this board's DP-2 path
//! uses (survey: scripts/gp107-vbios-dp-scripts.py in the GP107 experiment).
//!
//! Evidence class: nouveau (MIT) `nvkm/subdev/bios/init.c` (handlers,
//! `init_nvreg` address rewriting, execute-flag rules, condition table at
//! BIT 'I' + 6). Not derived from the 580 binary. Any other opcode is refused
//! with [`InitError::Unsupported`] rather than guessed.

/// Register, DPCD, VGA and delay access the scripts need.
pub trait InitIo {
    fn rd32(&mut self, reg: u32) -> u32;
    fn wr32(&mut self, reg: u32, value: u32);
    /// One DPCD byte over the output's AUX channel; `None` on failure.
    fn rd_aux(&mut self, addr: u32) -> Option<u8>;
    fn wr_aux(&mut self, addr: u32, value: u8);
    /// 8-bit VGA port at BAR0 0x601000 + port.
    fn rd_vga(&mut self, port: u16) -> u8;
    fn wr_vga(&mut self, port: u16, value: u8);
    fn delay_us(&mut self, us: u32);
}

/// What a display script may ask about its output.
#[derive(Clone, Copy, Debug, Default)]
pub struct InitContext {
    /// Output resource index (SOR number).
    pub or: Option<u32>,
    /// Link bitmask: 1 = link A, 2 = link B.
    pub link: u8,
    pub head: Option<u32>,
    /// DCB connector type of the output (0x47 = eDP).
    pub connector_type: Option<u8>,
    /// DP Info table output flags (SPPLL conditions).
    pub dp_flags: Option<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InitError {
    Unsupported { opcode: u8, offset: u16 },
    OutOfRange(u16),
    BadRegister(u32),
    MissingContext(u16),
    TooDeep,
    NoConditionTable,
}

const MAX_DEPTH: u8 = 8;
const MAX_STEPS: u32 = 4096;

struct Init<'a, I: InitIo> {
    rom: &'a [u8],
    ctx: InitContext,
    io: &'a mut I,
    execute: u8,
    conditions: Option<u16>,
    steps: u32,
}

/// Offset of the condition table (BIT 'I' entry + 6), if the ROM has one.
pub fn condition_table(rom: &[u8]) -> Option<u16> {
    let sig = rom.windows(5).position(|w| w == b"\xff\xb8BIT")?;
    let entries = *rom.get(sig + 10)?;
    let size = usize::from(*rom.get(sig + 9)?);
    for index in 0..usize::from(entries) {
        let entry = sig + 12 + index * size;
        if *rom.get(entry)? == b'I' {
            let offset = rd16(rom, entry + 4)?;
            return rd16(rom, usize::from(offset) + 6);
        }
    }
    None
}

fn rd8(rom: &[u8], at: usize) -> Option<u8> {
    rom.get(at).copied()
}

fn rd16(rom: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes([*rom.get(at)?, *rom.get(at + 1)?]))
}

fn rd32(rom: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes([
        *rom.get(at)?,
        *rom.get(at + 1)?,
        *rom.get(at + 2)?,
        *rom.get(at + 3)?,
    ]))
}

/// Run the script at `offset`.
pub fn run(
    rom: &[u8],
    offset: u16,
    ctx: InitContext,
    io: &mut impl InitIo,
) -> Result<(), InitError> {
    if offset == 0 {
        return Ok(());
    }
    let mut init = Init {
        rom,
        ctx,
        io,
        execute: 1,
        conditions: condition_table(rom),
        steps: 0,
    };
    init.exec(offset, 0)
}

impl<I: InitIo> Init<'_, I> {
    fn executing(&self) -> bool {
        self.execute == 1 || self.execute & 5 == 5
    }

    fn set_exec(&mut self, on: bool) {
        if on {
            self.execute &= 0xfd;
        } else {
            self.execute |= 0x02;
        }
    }

    fn b(&self, at: u16) -> Result<u8, InitError> {
        rd8(self.rom, usize::from(at)).ok_or(InitError::OutOfRange(at))
    }

    fn w(&self, at: u16) -> Result<u16, InitError> {
        rd16(self.rom, usize::from(at)).ok_or(InitError::OutOfRange(at))
    }

    fn d(&self, at: u16) -> Result<u32, InitError> {
        rd32(self.rom, usize::from(at)).ok_or(InitError::OutOfRange(at))
    }

    /// `init_nvreg`: bit 31 adds head * 0x800, bit 30 adds OR * 0x800 and,
    /// with bit 29, link B adds 0x80.
    fn nvreg(&self, reg: u32, at: u16) -> Result<u32, InitError> {
        let mut reg = reg & !3;
        if reg & 0x8000_0000 != 0 {
            let head = if self.executing() {
                self.ctx.head.ok_or(InitError::MissingContext(at))?
            } else {
                0
            };
            reg = (reg & !0x8000_0000) + head * 0x800;
        }
        if reg & 0x4000_0000 != 0 {
            let or = if self.executing() {
                self.ctx.or.ok_or(InitError::MissingContext(at))?
            } else {
                0
            };
            reg = (reg & !0x4000_0000) + or * 0x800;
            if reg & 0x2000_0000 != 0 {
                let link_b = self.executing() && self.ctx.link == 2;
                reg = (reg & !0x2000_0000) + u32::from(link_b) * 0x80;
            }
        }
        if reg & !0x00ff_fffc != 0 {
            return Err(InitError::BadRegister(reg));
        }
        Ok(reg)
    }

    fn rd(&mut self, reg: u32, at: u16) -> Result<u32, InitError> {
        let reg = self.nvreg(reg, at)?;
        Ok(if self.executing() {
            self.io.rd32(reg)
        } else {
            0
        })
    }

    fn wr(&mut self, reg: u32, value: u32, at: u16) -> Result<(), InitError> {
        let reg = self.nvreg(reg, at)?;
        if self.executing() {
            self.io.wr32(reg, value);
        }
        Ok(())
    }

    /// `init_mask`: `(old & !mask) | value`.
    fn mask(&mut self, reg: u32, mask: u32, value: u32, at: u16) -> Result<(), InitError> {
        let reg = self.nvreg(reg, at)?;
        if self.executing() {
            let old = self.io.rd32(reg);
            self.io.wr32(reg, (old & !mask) | value);
        }
        Ok(())
    }

    fn condition_met(&mut self, cond: u8, at: u16) -> Result<bool, InitError> {
        let table = self.conditions.ok_or(InitError::NoConditionTable)?;
        let entry = table
            .checked_add(u16::from(cond) * 12)
            .ok_or(InitError::OutOfRange(at))?;
        let (reg, mask, value) = (self.d(entry)?, self.d(entry + 4)?, self.d(entry + 8)?);
        Ok(self.rd(reg, at)? & mask == value)
    }

    fn delay_ms(&mut self, ms: u32) {
        for _ in 0..ms {
            self.io.delay_us(1000);
        }
    }

    fn exec(&mut self, start: u16, depth: u8) -> Result<(), InitError> {
        if depth >= MAX_DEPTH {
            return Err(InitError::TooDeep);
        }
        let mut at = start;
        loop {
            self.steps += 1;
            if self.steps > MAX_STEPS {
                return Err(InitError::TooDeep);
            }
            let opcode = self.b(at)?;
            match opcode {
                0x71 => return Ok(()), // DONE
                0x72 => {
                    // RESUME
                    self.set_exec(true);
                    at += 1;
                }
                0x38 => {
                    // NOT
                    self.execute ^= 0x02;
                    at += 1;
                }
                0x5b => {
                    // SUB_DIRECT
                    let target = self.w(at + 1)?;
                    if self.executing() {
                        self.exec(target, depth + 1)?;
                    }
                    at += 3;
                }
                0x6e => {
                    // NV_REG: (old & mask) | data
                    let (reg, mask, data) = (self.d(at + 1)?, self.d(at + 5)?, self.d(at + 9)?);
                    self.mask(reg, !mask, data, at)?;
                    at += 13;
                }
                0x7a => {
                    // ZM_REG
                    let (reg, mut data) = (self.d(at + 1)?, self.d(at + 5)?);
                    if reg == 0x200 {
                        data |= 1;
                    }
                    self.wr(reg, data, at)?;
                    at += 9;
                }
                0x47 => {
                    // ANDN_REG
                    let (reg, mask) = (self.d(at + 1)?, self.d(at + 5)?);
                    self.mask(reg, mask, 0, at)?;
                    at += 9;
                }
                0x48 => {
                    // OR_REG
                    let (reg, mask) = (self.d(at + 1)?, self.d(at + 5)?);
                    self.mask(reg, 0, mask, at)?;
                    at += 9;
                }
                0x58 => {
                    // ZM_REG_SEQUENCE
                    let (mut reg, count) = (self.d(at + 1)?, self.b(at + 5)?);
                    at += 6;
                    for _ in 0..count {
                        let data = self.d(at)?;
                        self.wr(reg, data, at)?;
                        reg += 4;
                        at += 4;
                    }
                }
                0x5f => {
                    // COPY_NV_REG
                    let sreg = self.d(at + 1)?;
                    let shift = self.b(at + 5)?;
                    let (smask, sxor, dreg, dmask) = (
                        self.d(at + 6)?,
                        self.d(at + 10)?,
                        self.d(at + 14)?,
                        self.d(at + 18)?,
                    );
                    let source = self.rd(sreg, at)?;
                    let shifted = if shift < 0x80 {
                        source >> shift
                    } else {
                        source << (0x100 - u32::from(shift))
                    };
                    self.mask(dreg, !dmask, (shifted & smask) ^ sxor, at)?;
                    at += 22;
                }
                0x74 => {
                    // TIME (microseconds)
                    let us = u32::from(self.w(at + 1)?);
                    if self.executing() {
                        if us < 1000 {
                            self.io.delay_us(us);
                        } else {
                            self.delay_ms((us + 900) / 1000);
                        }
                    }
                    at += 3;
                }
                0x57 => {
                    // LTIME (milliseconds)
                    let ms = u32::from(self.w(at + 1)?);
                    if self.executing() {
                        self.delay_ms(ms);
                    }
                    at += 3;
                }
                0x75 => {
                    // CONDITION
                    let cond = self.b(at + 1)?;
                    if !self.condition_met(cond, at)? {
                        self.set_exec(false);
                    }
                    at += 2;
                }
                0x56 => {
                    // CONDITION_TIME: up to min(retry * 50, 100) polls, 20 ms apart
                    let (cond, retry) = (self.b(at + 1)?, self.b(at + 2)?);
                    at += 3;
                    if self.executing() {
                        let polls = (u32::from(retry) * 50).min(100);
                        let mut met = false;
                        for _ in 0..polls {
                            if self.condition_met(cond, at)? {
                                met = true;
                                break;
                            }
                            self.delay_ms(20);
                        }
                        if !met {
                            self.set_exec(false);
                        }
                    }
                }
                0x3a => {
                    // GENERIC_CONDITION
                    let (cond, size) = (self.b(at + 1)?, self.b(at + 2)?);
                    at += 3;
                    match cond {
                        0 => {
                            // CONDITION_ID_INT_DP: connector is eDP
                            if self.executing()
                                && self
                                    .ctx
                                    .connector_type
                                    .ok_or(InitError::MissingContext(at))?
                                    != 0x47
                            {
                                self.set_exec(false);
                            }
                        }
                        1 | 2 => {
                            // CONDITION_ID_USE_SPPLL0/1: DP Info output flags
                            if let Some(flags) = self.ctx.dp_flags {
                                if flags & cond == 0 {
                                    self.set_exec(false);
                                }
                            } else if self.executing() {
                                return Err(InitError::MissingContext(at));
                            }
                        }
                        5 => {
                            // CONDITION_ID_ASSR_SUPPORT: DPCD 0x0d bit 0
                            let caps = if self.executing() {
                                self.io.rd_aux(0x0d).unwrap_or(0)
                            } else {
                                0
                            };
                            if caps & 1 == 0 {
                                self.set_exec(false);
                            }
                        }
                        7 => self.set_exec(false), // NO_PANEL_SEQ_DELAYS
                        _ => at += u16::from(size),
                    }
                }
                0x98 => {
                    // AUXCH: count x (mask, data) applied to one DPCD address
                    let (addr, count) = (self.d(at + 1)?, self.b(at + 5)?);
                    at += 6;
                    for _ in 0..count {
                        let (mask, data) = (self.b(at)?, self.b(at + 1)?);
                        if self.executing() {
                            let old = self.io.rd_aux(addr).unwrap_or(0) & mask;
                            self.io.wr_aux(addr, old | data);
                        }
                        at += 2;
                    }
                }
                0x52 => {
                    // CR: VGA CRTC register through 0x3d4/0x3d5
                    let (index, mask, data) = (self.b(at + 1)?, self.b(at + 2)?, self.b(at + 3)?);
                    if self.executing() {
                        self.io.wr_vga(0x3d4, index);
                        let old = self.io.rd_vga(0x3d5) & mask;
                        self.io.wr_vga(0x3d4, index);
                        self.io.wr_vga(0x3d5, old | data);
                    }
                    at += 4;
                }
                _ => return Err(InitError::Unsupported { opcode, offset: at }),
            }
        }
    }
}

#[cfg(test)]
#[path = "vbios_init_tests.rs"]
mod tests;
