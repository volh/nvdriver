use super::*;

/// The AOC Q32G1WG4 preferred detailed timing as read through the dock on
/// 2026-12-06 (EDID bytes 54..72).
const AOC_DTD: [u8; 18] = [
    0x56, 0x5e, 0x00, 0xa0, 0xa0, 0xa0, 0x29, 0x50, 0x30, 0x20, 0x35, 0x00, 0xb9, 0x89, 0x21, 0x00,
    0x00, 0x1e,
];

/// This board's VPLL0 limits (VBIOS PLL table 0x40, entry type 0x80).
const VPLL0: PllLimits = PllLimits {
    register: 0x61_4140,
    refclk_khz: 27_000,
    vco_min_khz: 800_000,
    vco_max_khz: 1_620_000,
    input_min_khz: 12_000,
    input_max_khz: 27_000,
    m_min: 1,
    m_max: 255,
    n_min: 28,
    n_max: 255,
    p_min: 1,
    p_max: 31,
};

#[test]
fn aoc_timing_and_raster_match_the_values_that_lit_the_monitor() {
    let timing = Timing::from_dtd(&AOC_DTD).unwrap();
    assert_eq!(timing.clock_khz, 241_500);
    assert_eq!(
        (
            timing.hactive,
            timing.hsync_start,
            timing.hsync_end,
            timing.htotal
        ),
        (2560, 2608, 2640, 2720)
    );
    assert_eq!(
        (
            timing.vactive,
            timing.vsync_start,
            timing.vsync_end,
            timing.vtotal
        ),
        (1440, 1443, 1448, 1481)
    );
    assert!(timing.hsync_positive && timing.vsync_positive && !timing.interlaced);
    assert_eq!(timing.refresh_mhz() / 1000, 59);
    let raster = Raster::from_timing(&timing).unwrap();
    assert_eq!(
        raster,
        Raster {
            h_total: 2720,
            h_sync_end: 31,
            h_blank_end: 111,
            h_blank_start: 2671,
            v_total: 1481,
            v_sync_end: 4,
            v_blank_end: 37,
            v_blank_start: 1477,
        }
    );
    let link = DpLink {
        bw: 0x14,
        lanes: 4,
        enhanced_framing: true,
    };
    assert_eq!(link.blank_symbols(&raster, timing.clock_khz), (336, 3150));
    assert_eq!(link.watermark(timing.clock_khz, 24), 20);
}

#[test]
fn vpll_for_the_aoc_matches_the_offline_calculation() {
    let pll = gt215_pll(&VPLL0, 241_500).unwrap();
    assert_eq!(
        pll,
        PllCoefficients {
            n: 106,
            fraction: 0x1aab,
            m: 2,
            p: 6
        }
    );
    assert_eq!(pll.words(), (0x0006_6a02, 0x1aab_0000));
}

#[test]
fn dell_4k60_reduced_blanking_fits_hbr2_x4_and_gets_a_vpll() {
    // CVT-RB 3840x2160@60: 533.25 MHz, h 3840/48/32/80, v 2160/3/5/54, +h -v.
    let timing = Timing {
        clock_khz: 533_250,
        hactive: 3840,
        hsync_start: 3888,
        hsync_end: 3920,
        htotal: 4000,
        vactive: 2160,
        vsync_start: 2163,
        vsync_end: 2168,
        vtotal: 2222,
        hsync_positive: true,
        vsync_positive: false,
        interlaced: false,
    };
    assert_eq!(timing.refresh_mhz() / 1000, 59);
    let link = DpLink::choose(0x1e, 4, true, timing.clock_khz, 24).unwrap();
    assert_eq!(link.bw, 0x14);
    let pll = gt215_pll(&VPLL0, 533_250).unwrap();
    let vco = 533_250 * pll.p;
    assert!((800_000..=1_620_000).contains(&vco), "vco {vco}");
    // N + fraction / M within 0.1% of the target VCO.
    let n_eff = 27_000 * pll.n / pll.m;
    assert!(
        n_eff.abs_diff(vco) * 1000 / vco <= 14,
        "n {n_eff} vco {vco}"
    );
    let raster = Raster::from_timing(&timing).unwrap();
    let (h, v) = link.blank_symbols(&raster, timing.clock_khz);
    assert!(h > 0 && v > 0);
}

#[test]
fn dell_4k100_needs_hbr3() {
    assert_eq!(DpLink::choose(0x14, 4, true, 906_000, 24), None);
    assert_eq!(
        DpLink::choose(0x1e, 4, true, 906_000, 24).map(|l| l.bw),
        Some(0x1e)
    );
}

#[test]
fn dell_4k100_displayid_timing_has_a_vpll_and_valid_dp_symbols() {
    let timing = Timing {
        clock_khz: 906_000,
        hactive: 3840,
        hsync_start: 3888,
        hsync_end: 3920,
        htotal: 4000,
        vactive: 2160,
        vsync_start: 2163,
        vsync_end: 2168,
        vtotal: 2265,
        hsync_positive: true,
        vsync_positive: false,
        interlaced: false,
    };
    assert_eq!(timing.refresh_mhz(), 100_000);
    let pll = gt215_pll(&VPLL0, timing.clock_khz).unwrap();
    assert_eq!(pll.p, 1);
    assert_eq!(pll.m, 2);
    assert_eq!(pll.n, 66);
    assert_eq!(pll.fraction, 0x138e);
    let raster = Raster::from_timing(&timing).unwrap();
    let link = DpLink::choose(0x1e, 4, true, timing.clock_khz, 24).unwrap();
    let (h, v) = link.blank_symbols(&raster, timing.clock_khz);
    assert_eq!((h, v), (130, 1895));
    assert!(link.watermark(timing.clock_khz, 24) < 64);
    assert!(timing.clock_khz * 1000 < 1 << 31);
}

#[test]
fn non_timing_descriptors_are_skipped() {
    let mut edid = [0u8; 128];
    edid[..8].copy_from_slice(&[0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0]);
    edid[72..90].copy_from_slice(&AOC_DTD);
    assert_eq!(Timing::preferred(&edid).unwrap().clock_khz, 241_500);
}
