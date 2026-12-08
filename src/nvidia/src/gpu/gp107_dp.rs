use super::gp107_display_mode::DpLink;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReceiverCaps(pub [u8; 16]);

impl ReceiverCaps {
    pub fn read(mut read: impl FnMut(u32, &mut [u8]) -> Result<(), i32>) -> Result<Self, i32> {
        let mut base = [0; 16];
        read(0, &mut base)?;
        if base[0] == 0 {
            return Err(-5);
        }
        if base[14] & 0x80 != 0 {
            let mut extended = [0; 16];
            read(0x2200, &mut extended)?;
            if extended[0] >= base[0] {
                base = extended;
            }
        }
        Ok(Self(base))
    }

    pub fn max_link(&self) -> Option<DpLink> {
        let lanes = u32::from(self.0[2] & 0x1f);
        if ![1, 2, 4].contains(&lanes) {
            return None;
        }
        let bw = [0x1e, 0x14, 0x0a, 0x06]
            .into_iter()
            .find(|&bw| bw <= u32::from(self.0[1]))?;
        Some(DpLink {
            bw,
            lanes,
            enhanced_framing: self.0[2] & 0x80 != 0,
        })
    }

    pub fn max_pixel_khz(&self) -> u32 {
        self.max_link()
            .map_or(0, |link| (link.capacity_kbps() * 97 / 100 / 24) as u32)
    }

    pub fn choose_link(&self, clock_khz: u32) -> Option<DpLink> {
        let link = self.max_link()?;
        DpLink::choose(link.bw, link.lanes, link.enhanced_framing, clock_khz, 24)
    }

    pub fn equalization_pattern(&self) -> TrainingPattern {
        if self.0[0] >= 0x14 && self.0[3] & 0x80 != 0 {
            TrainingPattern::Tps4
        } else if self.0[0] >= 0x12 && self.0[2] & 0x40 != 0 {
            TrainingPattern::Tps3
        } else {
            TrainingPattern::Tps2
        }
    }

    pub fn recovery_delay_us(&self) -> u32 {
        if self.0[0] >= 0x14 {
            100
        } else {
            self.interval_us().max(100)
        }
    }

    pub fn equalization_delay_us(&self) -> u32 {
        self.interval_us().max(400)
    }

    fn interval_us(&self) -> u32 {
        u32::from(self.0[14] & 0x7f) * 4000
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrainingPattern {
    Disabled,
    Tps1,
    Tps2,
    Tps3,
    Tps4,
}

impl TrainingPattern {
    pub fn source_word(self) -> u32 {
        match self {
            Self::Disabled => 0x1010_1010,
            Self::Tps1 => 0x0101_0101,
            Self::Tps2 => 0x0202_0202,
            Self::Tps3 => 0x0303_0303,
            Self::Tps4 => 0x1b1b_1b1b,
        }
    }

    pub fn sink_byte(self, previous: u8) -> u8 {
        let pattern = match self {
            Self::Disabled => 0,
            Self::Tps1 => 0x21,
            Self::Tps2 => 0x22,
            Self::Tps3 => 0x23,
            Self::Tps4 => 7,
        };
        (previous & !0x2f) | pattern
    }
}

#[derive(Default)]
pub struct TrainingState {
    pub recovery_tries: u32,
    pub equalization_tries: u32,
    pub status: [u8; 6],
    pub config: [u8; 4],
    pub post_cursor2: bool,
    pub post_cursor2_status: u8,
    pub post_cursor2_config: [u8; 2],
}

impl TrainingState {
    pub fn clock_recovered(&self, lanes: u32) -> bool {
        (0..lanes as usize).all(|lane| self.lane_status(lane) & 1 != 0)
    }

    pub fn equalized(&self, lanes: u32) -> bool {
        self.status[2] & 1 != 0 && (0..lanes as usize).all(|lane| self.lane_status(lane) & 7 == 7)
    }

    pub fn swing_exhausted(&self, lanes: u32) -> bool {
        (0..lanes as usize)
            .any(|lane| self.lane_status(lane) & 1 == 0 && self.config[lane] & 4 != 0)
    }

    fn lane_status(&self, lane: usize) -> u8 {
        (self.status[lane >> 1] >> ((lane & 1) * 4)) & 0xf
    }

    pub fn configure_lane(&mut self, lane: usize) -> (u8, u8, u8) {
        let adjust = (self.status[4 + (lane >> 1)] >> ((lane & 1) * 4)) & 0xf;
        let (mut pre, mut swing) = ((adjust & 0x0c) >> 2, adjust & 3);
        if pre >= 3 {
            pre = 3 | 4;
            swing = 3 - (pre & 3);
        } else if swing >= 3 - pre {
            swing = (3 - pre) | 4;
        }
        self.config[lane] = (pre << 3) | swing;
        let pc = (self.post_cursor2_status >> (lane * 2)) & 3;
        let encoded_pc = if pc == 3 { pc | 4 } else { pc };
        let shift = (lane & 1) * 4;
        self.post_cursor2_config[lane >> 1] =
            (self.post_cursor2_config[lane >> 1] & !(7 << shift)) | (encoded_pc << shift);
        (pc, swing & 3, pre & 3)
    }
}

#[cfg(test)]
#[path = "gp107_dp_tests.rs"]
mod tests;
