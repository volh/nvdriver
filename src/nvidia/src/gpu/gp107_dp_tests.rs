use super::*;

fn caps(revision: u8, rate: u8, lanes: u8, spread: u8, interval: u8) -> ReceiverCaps {
    let mut raw = [0; 16];
    raw[..4].copy_from_slice(&[revision, rate, lanes, spread]);
    raw[14] = interval;
    ReceiverCaps(raw)
}

#[test]
fn extended_caps_replace_legacy_hbr2_report() {
    let base = caps(0x12, 0x14, 0xc4, 1, 0x80);
    let extended = caps(0x14, 0x1e, 0xc4, 0x81, 0x80);
    let mut addresses = [u32::MAX; 2];
    let mut reads = 0;
    let actual = ReceiverCaps::read(|address, out| {
        addresses[reads] = address;
        reads += 1;
        let source = match address {
            0 => &base.0,
            0x2200 => &extended.0,
            _ => panic!("unexpected DPCD address"),
        };
        out.copy_from_slice(source);
        Ok(())
    })
    .unwrap();
    assert_eq!(addresses, [0, 0x2200]);
    assert_eq!(actual, extended);
    assert_eq!(actual.choose_link(906_000).unwrap().bw, 0x1e);
    assert_eq!(actual.max_pixel_khz(), 1_047_600);
    assert!(actual.choose_link(1_188_000).is_none());
}

#[test]
fn base_caps_without_extended_flag_need_only_one_read() {
    let expected = caps(0x12, 0x14, 0xc4, 1, 0);
    let mut reads = 0;
    let actual = ReceiverCaps::read(|address, out| {
        assert_eq!(address, 0);
        reads += 1;
        out.copy_from_slice(&expected.0);
        Ok(())
    });
    assert_eq!(actual, Ok(expected));
    assert_eq!(reads, 1);
    assert_eq!(expected.max_pixel_khz(), 698_400);
    assert!(expected.choose_link(906_000).is_none());
    assert_eq!(expected.choose_link(533_250).unwrap().bw, 0x14);
}

#[test]
fn extended_caps_with_older_revision_do_not_downgrade_base() {
    let base = caps(0x14, 0x1e, 0xc4, 0x81, 0x80);
    let older = caps(0x12, 0x14, 0xc4, 1, 0);
    let actual = ReceiverCaps::read(|address, out| {
        out.copy_from_slice(if address == 0 { &base.0 } else { &older.0 });
        Ok(())
    });
    assert_eq!(actual, Ok(base));
}

#[test]
fn extended_caps_with_same_revision_are_used() {
    let base = caps(0x14, 0x14, 0xc4, 1, 0x80);
    let extended = caps(0x14, 0x1e, 0xc4, 0x81, 0);
    let actual = ReceiverCaps::read(|address, out| {
        out.copy_from_slice(if address == 0 { &base.0 } else { &extended.0 });
        Ok(())
    });
    assert_eq!(actual, Ok(extended));
}

#[test]
fn capability_read_errors_are_not_hidden() {
    assert_eq!(ReceiverCaps::read(|_, _| Err(-110)), Err(-110));
    assert_eq!(ReceiverCaps::read(|_, _| Ok(())), Err(-5));
    let base = caps(0x12, 0x14, 0xc4, 1, 0x80);
    assert_eq!(
        ReceiverCaps::read(|address, out| {
            if address == 0 {
                out.copy_from_slice(&base.0);
                Ok(())
            } else {
                Err(-6)
            }
        }),
        Err(-6)
    );
}

#[test]
fn link_capacity_respects_actual_lane_count_and_standard_rates() {
    for lanes in [0, 3, 5, 31] {
        assert!(caps(0x14, 0x1e, lanes, 0x80, 0).max_link().is_none());
    }
    assert!(caps(0x14, 0x05, 4, 0x80, 0).max_link().is_none());
    assert_eq!(caps(0x14, 0xff, 4, 0x80, 0).max_link().unwrap().bw, 0x1e);
    let two_lane = caps(0x14, 0x1e, 0xc2, 0x81, 0);
    assert_eq!(two_lane.max_pixel_khz(), 523_800);
    assert!(two_lane.choose_link(906_000).is_none());
    assert!(two_lane.max_link().unwrap().enhanced_framing);
    assert!(
        !caps(0x14, 0x1e, 4, 0x80, 0)
            .max_link()
            .unwrap()
            .enhanced_framing
    );
}

#[test]
fn training_pattern_source_and_sink_encodings_are_distinct() {
    let cases = [
        (TrainingPattern::Disabled, 0x1010_1010, 0),
        (TrainingPattern::Tps1, 0x0101_0101, 0x21),
        (TrainingPattern::Tps2, 0x0202_0202, 0x22),
        (TrainingPattern::Tps3, 0x0303_0303, 0x23),
        (TrainingPattern::Tps4, 0x1b1b_1b1b, 7),
    ];
    for (pattern, source, sink) in cases {
        assert_eq!(pattern.source_word(), source);
        assert_eq!(pattern.sink_byte(0), sink);
        assert_eq!(pattern.sink_byte(0xff), 0xd0 | sink);
    }
    assert_eq!(TrainingPattern::Tps4.sink_byte(0x23) & 0x20, 0);
}

#[test]
fn training_patterns_and_delays_follow_receiver_revision() {
    let modern = caps(0x14, 0x1e, 0xc4, 0x81, 0x82);
    assert_eq!(modern.equalization_pattern(), TrainingPattern::Tps4);
    assert_eq!(modern.recovery_delay_us(), 100);
    assert_eq!(modern.equalization_delay_us(), 8000);
    let hbr2 = caps(0x12, 0x14, 0xc4, 1, 0x82);
    assert_eq!(hbr2.equalization_pattern(), TrainingPattern::Tps3);
    assert_eq!(hbr2.recovery_delay_us(), 8000);
    assert_eq!(hbr2.equalization_delay_us(), 8000);
    let legacy = caps(0x11, 0x0a, 0xc4, 0x81, 0);
    assert_eq!(legacy.equalization_pattern(), TrainingPattern::Tps2);
    assert_eq!(legacy.recovery_delay_us(), 100);
    assert_eq!(legacy.equalization_delay_us(), 400);
}

#[test]
fn lane_status_requires_all_active_lanes_and_alignment() {
    let mut state = TrainingState {
        status: [0x77, 0x71, 1, 0, 0, 0],
        ..TrainingState::default()
    };
    assert!(state.clock_recovered(4));
    assert!(!state.equalized(4));
    assert!(state.equalized(2));
    state.status[1] = 0x77;
    assert!(state.equalized(4));
    state.status[2] = 0;
    assert!(!state.equalized(4));
    state.status[1] = 0x70;
    assert!(!state.clock_recovered(4));
    state.config[2] = 4;
    assert!(state.swing_exhausted(4));
    assert!(!state.swing_exhausted(2));
}

#[test]
fn lane_drive_encodes_limits_and_replaces_post_cursor_requests() {
    let mut state = TrainingState::default();
    state.status[4] = 0xc3;
    assert_eq!(state.configure_lane(0), (0, 3, 0));
    assert_eq!(state.config[0], 7);
    assert_eq!(state.configure_lane(1), (0, 0, 3));
    assert_eq!(state.config[1], 0x38);
    state.post_cursor2_status = 0xff;
    state.configure_lane(0);
    state.configure_lane(1);
    assert_eq!(state.post_cursor2_config[0], 0x77);
    state.post_cursor2_status = 0;
    state.configure_lane(0);
    state.configure_lane(1);
    assert_eq!(state.post_cursor2_config[0], 0);
}
