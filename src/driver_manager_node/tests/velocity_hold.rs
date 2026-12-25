use super::*;

const TIMEOUT: Duration = Duration::from_millis(200);

#[test]
fn a_command_is_held_until_the_timeout_then_stopped_and_silent() {
    let hold = VelocityHold::new(TIMEOUT);
    let start = Instant::now();
    assert_eq!(hold.next(start), None);

    hold.set([0.5, 0.0, -1.0]);
    assert_eq!(hold.next(start), Some([0.5, 0.0, -1.0]));
    assert_eq!(hold.next(start + TIMEOUT), Some([0.5, 0.0, -1.0]));

    let stale = Instant::now() + TIMEOUT * 2;
    for _ in 0..STOP_REPEATS {
        assert_eq!(hold.next(stale), Some([0.0; 3]));
    }
    assert_eq!(hold.next(stale), None);
}

#[test]
fn clear_drops_the_command_and_its_trailing_stops() {
    let hold = VelocityHold::new(TIMEOUT);
    hold.set([0.5, 0.0, 0.0]);
    assert!(hold.next(Instant::now()).is_some());
    hold.clear();
    assert_eq!(hold.next(Instant::now()), None);
}
