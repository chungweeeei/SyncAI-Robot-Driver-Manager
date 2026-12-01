use super::*;

fn basic(motion_state: i64, hes: i64) -> String {
    format!(
        r#"{{"PatrolDevice":{{"Type":1002,"Command":6,"Items":{{"BasicStatus":{{"MotionState":{motion_state},"Gait":4097,"Charge":0,"HES":{hes}}}}}}}}}"#
    )
}

fn errors(list: &str) -> String {
    format!(r#"{{"PatrolDevice":{{"Type":1002,"Command":3,"Items":{{"ErrorList":[{list}]}}}}}}"#)
}

#[test]
fn it_changes_only_when_the_robot_says_something_new() {
    let mut report = Report::default();
    assert!(!report.is_complete());

    assert!(report.accept(&basic(17, 0)));
    assert!(report.is_complete() && report.link_alive);
    assert!(!report.accept(&basic(17, 0)));
    // A report of another kind leaves what it does not carry alone
    assert!(!report.accept(&errors(r#"{"errorCode":0,"component":0}"#)));
    assert_eq!(report.motion_state, Some(17));

    assert!(report.accept(&basic(2, 0)));
    assert!(report.soft_estop());
    assert!(report.accept(&basic(0, 1)));
    assert!(!report.soft_estop() && report.hard_estop);
}

#[test]
fn faults_come_and_go_with_the_abnormal_status_report() {
    let mut report = Report::default();
    report.accept(&basic(17, 0));

    assert!(report.accept(&errors(r#"{"errorCode":33297,"component":1}"#)));
    assert_eq!(
        report.errors,
        vec![ReportedError {
            code: 0x8211,
            component: 1
        }]
    );
    assert!(!report.accept(&basic(17, 0)));
    assert_eq!(report.errors.len(), 1);

    assert!(report.accept(&errors(r#"{"errorCode":0,"component":0}"#)));
    assert!(report.errors.is_empty());
}

#[test]
fn a_quiet_robot_keeps_its_last_word() {
    let mut report = Report::default();
    // Never heard: nothing was lost
    assert!(!report.link_lost());

    report.accept(&basic(2, 0));
    report.accept(&errors(r#"{"errorCode":32770,"component":33}"#));
    assert!(report.link_lost());
    assert!(!report.link_lost());
    assert!(!report.link_alive && report.soft_estop());
    assert_eq!(report.errors.len(), 1);

    assert!(report.accept(&basic(2, 0)));
    assert!(report.link_alive);
}
