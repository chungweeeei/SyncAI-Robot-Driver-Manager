use super::*;

#[test]
fn lidar_msg_type_parses_both_names_and_rejects_others() {
    assert_eq!("livox".parse(), Ok(LidarMsgType::Livox));
    assert_eq!("pointcloud2".parse(), Ok(LidarMsgType::PointCloud2));
    assert!("PointCloud2".parse::<LidarMsgType>().is_err());
    assert!("".parse::<LidarMsgType>().is_err());
}
