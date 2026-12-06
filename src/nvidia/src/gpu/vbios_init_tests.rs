use super::*;
extern crate std;
use std::collections::BTreeMap;
use std::vec::Vec;

#[derive(Default)]
struct Mock {
    regs: BTreeMap<u32, u32>,
    writes: Vec<(u32, u32)>,
    aux: BTreeMap<u32, u8>,
    vga: Vec<(u16, u8)>,
    crtc: BTreeMap<u8, u8>,
    index: u8,
    delays: u32,
}

impl InitIo for Mock {
    fn rd32(&mut self, reg: u32) -> u32 {
        *self.regs.get(&reg).unwrap_or(&0)
    }
    fn wr32(&mut self, reg: u32, value: u32) {
        self.regs.insert(reg, value);
        self.writes.push((reg, value));
    }
    fn rd_aux(&mut self, addr: u32) -> Option<u8> {
        Some(*self.aux.get(&addr).unwrap_or(&0))
    }
    fn wr_aux(&mut self, addr: u32, value: u8) {
        self.aux.insert(addr, value);
    }
    fn rd_vga(&mut self, port: u16) -> u8 {
        assert_eq!(port, 0x3d5);
        *self.crtc.get(&self.index).unwrap_or(&0)
    }
    fn wr_vga(&mut self, port: u16, value: u8) {
        self.vga.push((port, value));
        if port == 0x3d4 {
            self.index = value;
        } else {
            self.crtc.insert(self.index, value);
        }
    }
    fn delay_us(&mut self, us: u32) {
        self.delays += us;
    }
}

/// A ROM with a BIT table whose 'I' entry points at a condition table, and
/// the script bytes at 0x100.
fn rom(script: &[u8], conditions: &[(u32, u32, u32)]) -> Vec<u8> {
    let mut rom = std::vec![0u8; 0x400];
    rom[0x10..0x15].copy_from_slice(b"\xff\xb8BIT");
    rom[0x10 + 9] = 6; // entry size
    rom[0x10 + 10] = 1; // one entry
    let entry = 0x10 + 12;
    rom[entry] = b'I';
    rom[entry + 4..entry + 6].copy_from_slice(&0x40u16.to_le_bytes());
    rom[0x40 + 6..0x40 + 8].copy_from_slice(&0x300u16.to_le_bytes());
    for (index, (reg, mask, value)) in conditions.iter().enumerate() {
        let at = 0x300 + index * 12;
        rom[at..at + 4].copy_from_slice(&reg.to_le_bytes());
        rom[at + 4..at + 8].copy_from_slice(&mask.to_le_bytes());
        rom[at + 8..at + 12].copy_from_slice(&value.to_le_bytes());
    }
    rom[0x100..0x100 + script.len()].copy_from_slice(script);
    rom
}

fn op32(op: u8, words: &[u32]) -> Vec<u8> {
    let mut out = std::vec![op];
    for w in words {
        out.extend_from_slice(&w.to_le_bytes());
    }
    out
}

const SOR0_LINK_B: InitContext = InitContext {
    or: Some(0),
    link: 2,
    head: Some(0),
    connector_type: Some(0x46),
    dp_flags: Some(0x02),
};

#[test]
fn nv_reg_rewrites_or_and_link_and_keeps_masked_bits() {
    let mut script = op32(0x6e, &[0x6061_c10c, 0xffff_0000, 0x0000_1234]);
    script.push(0x71);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    io.regs.insert(0x61_c18c, 0xabcd_ffff);
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.regs[&0x61_c18c], 0xabcd_1234);
    let ctx_or1 = InitContext {
        or: Some(1),
        link: 1,
        ..SOR0_LINK_B
    };
    let mut io = Mock::default();
    run(&rom, 0x100, ctx_or1, &mut io).unwrap();
    assert_eq!(io.writes, std::vec![(0x61_c90c, 0x1234)]);
}

#[test]
fn condition_false_skips_until_resume_and_not_inverts() {
    let mut script = std::vec![0x75, 0x00];
    script.extend(op32(0x7a, &[0x61_0000, 1]));
    script.push(0x38); // NOT -> executing
    script.extend(op32(0x7a, &[0x61_0004, 2]));
    script.push(0x72); // RESUME
    script.extend(op32(0x7a, &[0x61_0008, 3]));
    script.push(0x71);
    let rom = rom(&script, &[(0x61_c000, 0xff, 0x55)]);
    let mut io = Mock::default();
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.writes, std::vec![(0x61_0004, 2), (0x61_0008, 3)]);
}

#[test]
fn sub_direct_runs_target_only_when_executing() {
    let mut script = std::vec![0x5b, 0x80, 0x01, 0x71];
    script.resize(0x80, 0);
    script.extend(op32(0x7a, &[0x61_0010, 7]));
    script.push(0x71);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.writes, std::vec![(0x61_0010, 7)]);
}

#[test]
fn auxch_reads_masks_and_writes_the_same_address() {
    let mut script = op32(0x98, &[0x107]);
    script.extend_from_slice(&[1, 0xef, 0x10, 0x71]);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    io.aux.insert(0x107, 0xff);
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.aux[&0x107], 0xff);
    io.aux.insert(0x107, 0x01);
    let mut script = op32(0x98, &[0x107]);
    script.extend_from_slice(&[1, 0x00, 0x10, 0x71]);
    let rom = super::tests::rom(&script, &[]);
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.aux[&0x107], 0x10);
}

#[test]
fn cr_writes_index_then_masked_data() {
    let rom = rom(&[0x52, 0x1a, 0xf0, 0x05, 0x71], &[]);
    let mut io = Mock::default();
    io.crtc.insert(0x1a, 0x3c);
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.crtc[&0x1a], 0x35);
}

#[test]
fn copy_nv_reg_shifts_masks_and_xors() {
    let mut script = std::vec![0x5f];
    script.extend_from_slice(&0x61_c000u32.to_le_bytes());
    script.push(0x04); // shift right 4
    for w in [0x0000_000fu32, 0x0000_0001, 0x61_c004, 0xffff_fff0] {
        script.extend_from_slice(&w.to_le_bytes());
    }
    script.push(0x71);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    io.regs.insert(0x61_c000, 0x0000_00a0);
    io.regs.insert(0x61_c004, 0x1234_5678);
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.regs[&0x61_c004], 0x1234_5670 | ((0xa & 0xf) ^ 1));
}

#[test]
fn generic_condition_edp_and_sppll() {
    let mut script = std::vec![0x3a, 0x00, 0x00];
    script.extend(op32(0x7a, &[0x61_0000, 1]));
    script.push(0x72);
    script.extend_from_slice(&[0x3a, 0x02, 0x00]);
    script.extend(op32(0x7a, &[0x61_0004, 2]));
    script.push(0x71);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    run(&rom, 0x100, SOR0_LINK_B, &mut io).unwrap();
    assert_eq!(io.writes, std::vec![(0x61_0004, 2)]);
}

#[test]
fn time_delays_and_unknown_opcode_is_refused() {
    let rom = rom(&[0x74, 0xe8, 0x03, 0x99, 0x71], &[]);
    let mut io = Mock::default();
    assert_eq!(
        run(&rom, 0x100, SOR0_LINK_B, &mut io),
        Err(InitError::Unsupported {
            opcode: 0x99,
            offset: 0x103
        })
    );
    assert_eq!(io.delays, 1000);
}

#[test]
fn missing_or_is_reported_not_guessed() {
    let mut script = op32(0x7a, &[0x4061_c00c, 1]);
    script.push(0x71);
    let rom = rom(&script, &[]);
    let mut io = Mock::default();
    let ctx = InitContext {
        or: None,
        ..SOR0_LINK_B
    };
    assert_eq!(
        run(&rom, 0x100, ctx, &mut io),
        Err(InitError::MissingContext(0x100))
    );
    assert!(io.writes.is_empty());
}
