use super::*;

#[test]
fn lidar_msg_type_parses_both_names_and_rejects_others() {
    assert_eq!("livox".parse(), Ok(LidarMsgType::Livox));
    assert_eq!("pointcloud2".parse(), Ok(LidarMsgType::PointCloud2));
    assert!("PointCloud2".parse::<LidarMsgType>().is_err());
    assert!("".parse::<LidarMsgType>().is_err());
}

#[test]
fn protocol_parses_every_robot_and_rejects_others() {
    assert_eq!("g23".parse(), Ok(Protocol::G23));
    assert_eq!("g23_sim".parse(), Ok(Protocol::G23Sim));
    assert_eq!("m20".parse(), Ok(Protocol::M20));
    assert_eq!("lite3".parse(), Ok(Protocol::Lite3));
    assert!("Lite3".parse::<Protocol>().is_err());
}
