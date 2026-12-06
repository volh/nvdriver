//! Mode, pixel-PLL and DisplayPort stream math for the GP107 display path,
//! computed from the monitor's EDID and the VBIOS tables instead of constants.
//!
//! Evidence class: nouveau (MIT): `dispnv50/head.c` (`nv50_head_atomic_check_mode`),
//! `nvkm/subdev/clk/pllgt215.c` (`gt215_pll_calc`), `nvkm/subdev/bios/pll.c`
//! (PLL limits table 0x40), `nvkm/engine/disp/nv50.c` (`nv50_disp_super_2_2_dp`
//! without `activesym`, as on GM200/GP10x); EDID 1.3 detailed timing layout.
//! Checked against the values that lit the AOC Q32G1WG4 on 2026-12-06.

/// A display timing (EDID detailed timing descriptor).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    pub clock_khz: u32,
    pub hactive: u32,
    pub hsync_start: u32,
    pub hsync_end: u32,
    pub htotal: u32,
    pub vactive: u32,
    pub vsync_start: u32,
    pub vsync_end: u32,
    pub vtotal: u32,
    pub hsync_positive: bool,
    pub vsync_positive: bool,
    pub interlaced: bool,
}

impl Timing {
    /// Parse one 18-byte detailed timing descriptor; `None` for other descriptors.
    pub fn from_dtd(d: &[u8]) -> Option<Self> {
        if d.len() < 18 {
            return None;
        }
        let clock = u32::from(u16::from_le_bytes([d[0], d[1]])) * 10;
        if clock == 0 {
            return None;
        }
        let hactive = u32::from(d[2]) | u32::from(d[4] >> 4) << 8;
        let hblank = u32::from(d[3]) | u32::from(d[4] & 0xf) << 8;
        let vactive = u32::from(d[5]) | u32::from(d[7] >> 4) << 8;
        let vblank = u32::from(d[6]) | u32::from(d[7] & 0xf) << 8;
        let hsync_offset = u32::from(d[8]) | u32::from(d[11] >> 6) << 8;
        let hsync_width = u32::from(d[9]) | u32::from((d[11] >> 4) & 3) << 8;
        let vsync_offset = u32::from(d[10] >> 4) | u32::from((d[11] >> 2) & 3) << 4;
        let vsync_width = u32::from(d[10] & 0xf) | u32::from(d[11] & 3) << 4;
        let flags = d[17];
        let digital_separate = flags & 0x18 == 0x18;
        Some(Self {
            clock_khz: clock,
            hactive,
            hsync_start: hactive + hsync_offset,
            hsync_end: hactive + hsync_offset + hsync_width,
            htotal: hactive + hblank,
            vactive,
            vsync_start: vactive + vsync_offset,
            vsync_end: vactive + vsync_offset + vsync_width,
            vtotal: vactive + vblank,
            hsync_positive: digital_separate && flags & 0x02 != 0,
            vsync_positive: digital_separate && flags & 0x04 != 0,
            interlaced: flags & 0x80 != 0,
        })
    }

    /// The preferred timing: the first detailed timing of the EDID base block.
    pub fn preferred(edid: &[u8]) -> Option<Self> {
        if edid.len() < 128 || edid[..8] != [0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0] {
            return None;
        }
        (0..4).find_map(|i| Self::from_dtd(&edid[54 + i * 18..72 + i * 18]))
    }

    /// Refresh rate in millihertz.
    pub fn refresh_mhz(&self) -> u32 {
        (u64::from(self.clock_khz) * 1_000_000 / (u64::from(self.htotal) * u64::from(self.vtotal)))
            as u32
    }
}

/// Head raster fields (`nv50_head_atomic_check_mode`), progressive only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Raster {
    pub h_total: u32,
    pub h_sync_end: u32,
    pub h_blank_end: u32,
    pub h_blank_start: u32,
    pub v_total: u32,
    pub v_sync_end: u32,
    pub v_blank_end: u32,
    pub v_blank_start: u32,
}

impl Raster {
    pub fn from_timing(t: &Timing) -> Option<Self> {
        if t.interlaced || t.hsync_start >= t.hsync_end || t.vsync_start >= t.vsync_end {
            return None;
        }
        let h_blank_end = t.htotal.checked_sub(t.hsync_start)?.checked_sub(1)?;
        let v_blank_end = t.vtotal.checked_sub(t.vsync_start)?.checked_sub(1)?;
        Some(Self {
            h_total: t.htotal,
            h_sync_end: t.hsync_end - t.hsync_start - 1,
            h_blank_end,
            h_blank_start: h_blank_end + t.hactive,
            v_total: t.vtotal,
            v_sync_end: t.vsync_end - t.vsync_start - 1,
            v_blank_end,
            v_blank_start: v_blank_end + t.vactive,
        })
    }
}

/// VBIOS PLL limits (table version 0x40).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PllLimits {
    pub register: u32,
    pub refclk_khz: u32,
    pub vco_min_khz: u32,
    pub vco_max_khz: u32,
    pub input_min_khz: u32,
    pub input_max_khz: u32,
    pub m_min: u32,
    pub m_max: u32,
    pub n_min: u32,
    pub n_max: u32,
    pub p_min: u32,
    pub p_max: u32,
}

fn rd8(rom: &[u8], at: usize) -> Option<u32> {
    rom.get(at).map(|&b| u32::from(b))
}

fn rd16(rom: &[u8], at: usize) -> Option<u32> {
    Some(rd8(rom, at)? | rd8(rom, at + 1)? << 8)
}

fn rd32(rom: &[u8], at: usize) -> Option<u32> {
    Some(rd16(rom, at)? | rd16(rom, at + 2)? << 16)
}

fn bit_entry(rom: &[u8], id: u8) -> Option<(u32, usize)> {
    let sig = rom.windows(5).position(|w| w == b"\xff\xb8BIT")?;
    let (size, count) = (rd8(rom, sig + 9)? as usize, rd8(rom, sig + 10)? as usize);
    (0..count).find_map(|i| {
        let entry = sig + 12 + i * size;
        (rd8(rom, entry)? == u32::from(id))
            .then(|| Some((rd8(rom, entry + 1)?, rd16(rom, entry + 4)? as usize)))?
    })
}

/// PLL limits for PLL `kind` (0x80 + head = VPLL) from the BIT 'C' table.
pub fn pll_limits(rom: &[u8], kind: u8) -> Option<PllLimits> {
    let (version, offset) = bit_entry(rom, b'C')?;
    let table = match version {
        1 => rd16(rom, offset + 8)? as usize,
        2 => rd32(rom, offset)? as usize,
        _ => return None,
    };
    if rd8(rom, table)? != 0x40 {
        return None;
    }
    let (hdr, len, cnt) = (
        rd8(rom, table + 1)? as usize,
        rd8(rom, table + 2)? as usize,
        rd8(rom, table + 3)? as usize,
    );
    let entry = (0..cnt)
        .map(|i| table + hdr + i * len)
        .find(|&e| rd8(rom, e) == Some(u32::from(kind)))?;
    let limits = rd16(rom, entry + 1)? as usize;
    Some(PllLimits {
        register: rd32(rom, entry + 3)?,
        refclk_khz: rd16(rom, entry + 9)? * 1000,
        vco_min_khz: rd16(rom, limits)? * 1000,
        vco_max_khz: rd16(rom, limits + 2)? * 1000,
        input_min_khz: rd16(rom, limits + 4)? * 1000,
        input_max_khz: rd16(rom, limits + 6)? * 1000,
        m_min: rd8(rom, limits + 8)?,
        m_max: rd8(rom, limits + 9)?,
        n_min: rd8(rom, limits + 10)?,
        n_max: rd8(rom, limits + 11)?,
        p_min: rd8(rom, limits + 12)?,
        p_max: rd8(rom, limits + 13)?,
    })
}

/// PLL coefficients from `gt215_pll_calc` with a fractional N.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PllCoefficients {
    pub n: u32,
    pub fraction: u32,
    pub m: u32,
    pub p: u32,
}

impl PllCoefficients {
    /// `gf100_devinit_pll_set` words for VPLL: reg+0x04 and reg+0x10.
    pub fn words(&self) -> (u32, u32) {
        (self.p << 16 | self.n << 8 | self.m, self.fraction << 16)
    }
}

pub fn gt215_pll(limits: &PllLimits, khz: u32) -> Option<PllCoefficients> {
    if khz == 0 || limits.refclk_khz == 0 || limits.input_max_khz == 0 || limits.input_min_khz == 0
    {
        return None;
    }
    let p = (limits.vco_max_khz / khz).clamp(limits.p_min, limits.p_max);
    let mut low_m =
        ((limits.refclk_khz + limits.input_max_khz) / limits.input_max_khz).max(limits.m_min);
    let high_m =
        ((limits.refclk_khz + limits.input_min_khz) / limits.input_min_khz).min(limits.m_max);
    low_m = low_m.min(high_m);
    let reference = u64::from(limits.refclk_khz);
    for m in low_m..=high_m {
        let target = u64::from(khz) * u64::from(p) * u64::from(m);
        let mut n = target / reference;
        if target % reference < reference / 2 {
            n = n.checked_sub(1)?;
        }
        let remainder = target - n * reference;
        if n < u64::from(limits.n_min) {
            continue;
        }
        if n > u64::from(limits.n_max) {
            break;
        }
        let fraction =
            (((remainder << 13) + reference / 2) / reference).wrapping_sub(4096) & 0xffff;
        return Some(PllCoefficients {
            n: n as u32,
            fraction: fraction as u32,
            m,
            p,
        });
    }
    None
}

/// DisplayPort link: `bw` in 0.27 Gbps units (0x06, 0x0a, 0x14, 0x1e), lanes 1/2/4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DpLink {
    pub bw: u32,
    pub lanes: u32,
    pub enhanced_framing: bool,
}

impl DpLink {
    /// Payload capacity in kbit/s (8b/10b: 8 data bits per symbol).
    pub fn capacity_kbps(&self) -> u64 {
        u64::from(self.bw) * 27_000 * 8 * u64::from(self.lanes)
    }

    /// Whether a mode of `khz` at `bpp` fits, keeping 3% for framing overhead.
    pub fn fits(&self, khz: u32, bpp: u32) -> bool {
        u64::from(khz) * u64::from(bpp) * 100 <= self.capacity_kbps() * 97
    }

    /// The lowest standard rate up to `max_bw` that carries the mode on `lanes`.
    pub fn choose(
        max_bw: u32,
        lanes: u32,
        enhanced_framing: bool,
        khz: u32,
        bpp: u32,
    ) -> Option<Self> {
        [0x06, 0x0a, 0x14, 0x1e]
            .into_iter()
            .filter(|&bw| bw <= max_bw)
            .map(|bw| Self {
                bw,
                lanes,
                enhanced_framing,
            })
            .find(|link| link.fits(khz, bpp))
    }

    /// Audio symbol counts per hblank and vblank (`nv50_disp_super_2_2_dp`).
    pub fn blank_symbols(&self, raster: &Raster, khz: u32) -> (u32, u32) {
        let link_kbps = u64::from(self.bw) * 27_000;
        let h = u64::from(raster.h_blank_end + raster.h_total - raster.h_blank_start - 7)
            * link_kbps
            / u64::from(khz);
        let h = h as i64 - 3 * i64::from(self.enhanced_framing) - 12 / i64::from(self.lanes);
        let v =
            u64::from(raster.v_blank_start - raster.v_blank_end - 25) * link_kbps / u64::from(khz);
        let v = v as i64 - (36 / i64::from(self.lanes) + 3) - 1;
        (h.max(0) as u32, v.max(0) as u32)
    }

    /// Watermark (`nv50_disp_super_2_2_dp` with TU fixed at 64, no `activesym`).
    pub fn watermark(&self, khz: u32, depth: u32) -> u32 {
        const SYMBOL: u64 = 100_000;
        let link_kbps = u64::from(self.bw) * 27_000;
        let data_rate = u64::from(khz) * u64::from(depth) / 8 / u64::from(self.lanes);
        let ratio = data_rate * SYMBOL / link_kbps;
        let unk = SYMBOL.saturating_sub(ratio) * 64 * ratio / SYMBOL / SYMBOL;
        (unk + 6) as u32
    }
}

#[cfg(test)]
#[path = "gp107_display_mode_tests.rs"]
mod tests;
