#include "config.h"

CONFIG::CONFIG(QObject* parent) : QObject(parent)
{

}

CONFIG::~CONFIG()
{

}

const QString& CONFIG::get_config_path(void)
{
    return config_path;
}

void CONFIG::set_config_path(const QString& path)
{
    config_path = path;
}

int CONFIG::get_lidar_sensor_num(void)
{
    return lidar_sensor_num;
}

void CONFIG::memory_reserve(void)
{
    // LIDAR
    TF_ROBOT_TO_LDIAR.reserve(lidar_sensor_num);
    TF_OFFSET_ROBOT_TO_LDIAR.reserve(lidar_sensor_num);
    CALIB_TF_ROBOT_TO_LDIAR.reserve(lidar_sensor_num);
    LIDAR_IP_ADDRESS.reserve(lidar_sensor_num);
    LIDAR_TYPE.reserve(lidar_sensor_num);
    CALIB_POINT_CLOUD_COLOR.reserve(lidar_sensor_num);

    // CAM
    TF_ROBOT_TO_CAM.reserve(cam_sensor_num);
    TF_OFFSET_ROBOT_TO_CAM.reserve(cam_sensor_num);
    CALIB_TF_ROBOT_TO_CAM.reserve(cam_sensor_num);
    CAM_TYPE.reserve(cam_sensor_num);
    CAM_SERIAL_NUMBER.reserve(cam_sensor_num);
    CAM_INTRINSIC_VECTOR.reserve(orbbec_cam_num);
}

void CONFIG::load_config(void)
{
    QFileInfo config_info(config_path);
    if(!config_info.exists() || !config_info.isFile())
    {
        printf(COLOR_RED "[CONFIG - load_config] %s, load failed\n" COLOR_WHITE, config_path.toLocal8Bit().data());
        return;
    }

    QFile config_file(config_path);
    if(!config_file.open(QIODevice::ReadOnly))
    {
        printf(COLOR_RED "[CONFIG - load_config] %s, open failed\n" COLOR_WHITE, config_path.toLocal8Bit().data());
        return;
    }

    QByteArray data = config_file.readAll();
    QJsonDocument doc = QJsonDocument::fromJson(data);
    if(doc.isNull())
    {
        printf(COLOR_RED "[CONFIG - load_config] %s, json file size is 0\n" COLOR_WHITE, config_path.toLocal8Bit().data());
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);

    // reload 시 push_back 중복 방지: clear 없이는 옛 항목이 인덱스 0..n-1에 남아 리로드가 무효가 됨
    TF_ROBOT_TO_LDIAR.clear();
    TF_OFFSET_ROBOT_TO_LDIAR.clear();
    CALIB_TF_ROBOT_TO_LDIAR.clear();
    LIDAR_TYPE.clear();
    LIDAR_IP_ADDRESS.clear();
    CALIB_POINT_CLOUD_COLOR.clear();
    TF_ROBOT_TO_CAM.clear();
    TF_OFFSET_ROBOT_TO_CAM.clear();
    CALIB_TF_ROBOT_TO_CAM.clear();
    CAM_TYPE.clear();
    CAM_SERIAL_NUMBER.clear();
    CAM_INTRINSIC_VECTOR.clear();

    QJsonObject obj_root = doc.object();
    {
        QJsonObject obj_unit = obj_root["sensor"].toObject();

        lidar_sensor_num = obj_unit["LIDAR_SENSOR_NUM"].toString().toInt();
        if( 0 == lidar_sensor_num)
        {
            printf(COLOR_RED "[CONFIG - load_config] LIDAR Sensor Numer is 0\n" COLOR_WHITE);
            return;
        }
        printf(COLOR_WHITE "[CONFIG] LiDAR_SENSOR_NUM, %d\n" COLOR_WHITE, lidar_sensor_num);

        sick_lidar_num = obj_unit["SICK_LIDAR_NUM"].toString().toInt();
        printf(COLOR_WHITE "[CONFIG] SICK_LiDAR_SENSOR_NUM, %d\n" COLOR_WHITE, sick_lidar_num);



        // lvx...num



        cam_sensor_num = obj_unit["CAM_SENSOR_NUM"].toString().toInt();
        if(0 == cam_sensor_num)
        {
            printf(COLOR_RED "[CONFIG - load_config] CAM Sensor Numer is 0\n" COLOR_WHITE);
            return;
        }
        printf(COLOR_WHITE "[CONFIG] CAM_SENSOR_NUM, %d\n" COLOR_WHITE, cam_sensor_num);

        orbbec_cam_num = obj_unit["ORBBEC_CAM_NUM"].toString().toInt();
        printf(COLOR_WHITE "[CONFIG] ORBBEC_CAM_NUM, %d\n" COLOR_WHITE, orbbec_cam_num);

        memory_reserve();
    }

    {
        QJsonObject obj_unit = obj_root["robot"].toObject();

        ROBOT_SIZE_X[0] = obj_unit["ROBOT_SIZE_MIN_X"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MIN_X, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MIN_X"].toString().toLocal8Bit().data());

        ROBOT_SIZE_X[1] = obj_unit["ROBOT_SIZE_MAX_X"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MAX_X, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MAX_X"].toString().toLocal8Bit().data());

        ROBOT_SIZE_Y[0] = obj_unit["ROBOT_SIZE_MIN_Y"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MIN_Y, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MIN_Y"].toString().toLocal8Bit().data());

        ROBOT_SIZE_Y[1] = obj_unit["ROBOT_SIZE_MAX_Y"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MAX_Y, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MAX_Y"].toString().toLocal8Bit().data());

        ROBOT_SIZE_Z[0] = obj_unit["ROBOT_SIZE_MIN_Z"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MIN_Z, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MIN_Z"].toString().toLocal8Bit().data());

        ROBOT_SIZE_Z[1] = obj_unit["ROBOT_SIZE_MAX_Z"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] ROBOT_SIZE_MAX_Z, %s\n" COLOR_WHITE, obj_unit["ROBOT_SIZE_MAX_Z"].toString().toLocal8Bit().data());

        for(int idx = 0; idx < lidar_sensor_num; ++idx)
        {
            QString tf_robot_to_lidar = QString("TF_ROBOT_TO_LIDAR_%1").arg(idx);
            TF_ROBOT_TO_LDIAR.push_back(string_to_TF(obj_unit[tf_robot_to_lidar].toString()));
            std::cout << tf_robot_to_lidar.toStdString() << "\n" << TF_ROBOT_TO_LDIAR[idx] << std::endl;
        }

        for(int idx = 0; idx < cam_sensor_num; ++idx)
        {
            QString tf_robot_to_cam = QString("TF_ROBOT_TO_CAM_%1").arg(idx);
            TF_ROBOT_TO_CAM.push_back(string_to_TF(obj_unit[tf_robot_to_cam].toString()));
            std::cout << tf_robot_to_cam.toStdString() << "\n" << TF_ROBOT_TO_CAM[idx] << std::endl;
        }
    }

    {
        QJsonObject obj = obj_root["lidar"].toObject();

        {
            QJsonObject obj_unit = obj["sick_lidar"].toObject();

            SICK_LIDAR_HOST_IP = obj_unit["SICK_LIDAR_HOST_IP"].toString().toStdString();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_HOST_IP, %s\n" COLOR_WHITE, SICK_LIDAR_HOST_IP.data());

            int idx = 0;

            for(; idx < sick_lidar_num; ++idx)
            {
                LIDAR_TYPE.emplace_back("sick");

                QString lidar_ip_number = QString("LIDAR_IP_ADDRESS_%1").arg(idx);
                LIDAR_IP_ADDRESS.push_back(obj_unit[lidar_ip_number].toString().toStdString());
                std::cout << lidar_ip_number.toStdString() << " : " << LIDAR_IP_ADDRESS[idx] << std::endl;
            }

            for(int sick_idx = 0; sick_idx < sick_lidar_num; ++sick_idx)
            {
                QString point_cloud_color = QString("POINT_CLOUD_COLOR_%1").arg(sick_idx);
                CALIB_POINT_CLOUD_COLOR.emplace_back(string_to_COLOR(obj_unit[point_cloud_color].toString()));

                point_cloud_color += " : " + QString(" : %1 %2 %3").arg(CALIB_POINT_CLOUD_COLOR[sick_idx][0])
                        .arg(CALIB_POINT_CLOUD_COLOR[sick_idx][1])
                        .arg(CALIB_POINT_CLOUD_COLOR[sick_idx][2]);

                std::cout << point_cloud_color.toStdString() << std::endl;
            }

            SICK_LIDAR_MIN_RANGE = obj_unit["LIDAR_MIN_RANGE"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_MIN_RANGE, %lf\n" COLOR_WHITE, SICK_LIDAR_MIN_RANGE);

            SICK_LIDAR_MAX_RANGE = obj_unit["LIDAR_MAX_RANGE"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_MAX_RANGE, %lf\n" COLOR_WHITE, SICK_LIDAR_MAX_RANGE);

            SICK_LIDAR_MIN_ANGLE = obj_unit["LIDAR_MIN_ANGLE"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_MIN_ANGLE, %lf\n" COLOR_WHITE, SICK_LIDAR_MIN_ANGLE);

            SICK_LIDAR_MAX_ANGLE = obj_unit["LIDAR_MAX_ANGLE"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_MAX_ANGLE, %lf\n" COLOR_WHITE, SICK_LIDAR_MAX_ANGLE);

            SICK_LIDAR_ANGLE_OFFSET = obj_unit["LIDAR_ANGLE_OFFSET"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_ANGLE_OFFSET, %lf\n" COLOR_WHITE, SICK_LIDAR_ANGLE_OFFSET);

            SICK_LIDAR_RECENT_TIME_LIMIT = obj_unit["LIDAR_RECENT_TIME_LIMIT"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] SICK_LIDAR_RECENT_TIME_LIMIT, %lf\n" COLOR_WHITE, SICK_LIDAR_RECENT_TIME_LIMIT);


            // lvx... idx ~
            // printf(COLOR_WHITE "\n[CONFIG] LVX config\n" COLOR_WHITE);


        }

        {
            QJsonObject obj_unit = obj["calib"].toObject();

            for(int idx = 0; idx < lidar_sensor_num; ++idx)
            {
                QString tf_offset_robot_to_lidar = QString("TF_OFFSET_ROBOT_TO_LIDAR_%1").arg(idx);
                TF_OFFSET_ROBOT_TO_LDIAR.push_back(string_to_TF(obj_unit[tf_offset_robot_to_lidar].toString()));
                std::cout << tf_offset_robot_to_lidar.toStdString() << "\n" << TF_OFFSET_ROBOT_TO_LDIAR[idx] << std::endl;
            }

            for(int idx = 0; idx < lidar_sensor_num; ++idx)
            {
                QString calib_tf_robot_to_lidar = QString("CALIB_TF_ROBOT_TO_LIDAR_%1").arg(idx);
                Eigen::Matrix4d calib_tf_origin_to_lidar = TF_ROBOT_TO_LDIAR[idx] * TF_OFFSET_ROBOT_TO_LDIAR[idx];

                CALIB_TF_ROBOT_TO_LDIAR.push_back(calib_tf_origin_to_lidar);
                std::cout << calib_tf_robot_to_lidar.toStdString() << "\n" << calib_tf_origin_to_lidar << std::endl;
            }

            TF_OFFSET_ROBOT_TO_LDIAR_ALL = string_to_TF(obj_unit["TF_OFFSET_ROBOT_TO_LDIAR_ALL"].toString());
            std::cout << "TF_OFFSET_ROBOT_TO_LDIAR_ALL : \n" << TF_OFFSET_ROBOT_TO_LDIAR_ALL << std::endl;

            // 키 없으면(구버전 config) 기본값 0.0(미설정) 유지
            if(obj_unit.contains("CALIB_CORNER_WALL_X_M"))
            {
                CALIB_CORNER_WALL_X_M = obj_unit["CALIB_CORNER_WALL_X_M"].toString().toDouble();
            }
            if(obj_unit.contains("CALIB_CORNER_WALL_Y_M"))
            {
                CALIB_CORNER_WALL_Y_M = obj_unit["CALIB_CORNER_WALL_Y_M"].toString().toDouble();
            }
            printf(COLOR_WHITE "[CONFIG] CALIB_CORNER_WALL_X_M %lf, Y_M %lf\n" COLOR_WHITE,
                   CALIB_CORNER_WALL_X_M, CALIB_CORNER_WALL_Y_M);

            // 키 없으면(구버전 config) in-class 기본값 유지 — 조용히 0 되는 회귀 방지
            if(obj_unit.contains("REFLECT_INTENSITY_THRESHOLD"))
            {
                REFLECT_INTENSITY_THRESHOLD = obj_unit["REFLECT_INTENSITY_THRESHOLD"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_CLUSTER_GAP_M"))
            {
                REFLECT_CLUSTER_GAP_M = obj_unit["REFLECT_CLUSTER_GAP_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_MIN_POINTS"))
            {
                REFLECT_MIN_POINTS = obj_unit["REFLECT_MIN_POINTS"].toString().toInt();
            }
            if(obj_unit.contains("REFLECT_MAX_WIDTH_RATIO"))
            {
                REFLECT_MAX_WIDTH_RATIO = obj_unit["REFLECT_MAX_WIDTH_RATIO"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_MAX_GAP_RATIO"))
            {
                REFLECT_MAX_GAP_RATIO = obj_unit["REFLECT_MAX_GAP_RATIO"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_CENTER_WIDTH_M"))
            {
                REFLECT_CENTER_WIDTH_M = obj_unit["REFLECT_CENTER_WIDTH_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_BELOW_WIDTH_M"))
            {
                REFLECT_BELOW_WIDTH_M = obj_unit["REFLECT_BELOW_WIDTH_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_BELOW_COUNT"))
            {
                REFLECT_BELOW_COUNT = obj_unit["REFLECT_BELOW_COUNT"].toString().toInt();
            }
            if(obj_unit.contains("REFLECT_BELOW_GAP_M"))
            {
                REFLECT_BELOW_GAP_M = obj_unit["REFLECT_BELOW_GAP_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_ABOVE_WIDTH_M"))
            {
                REFLECT_ABOVE_WIDTH_M = obj_unit["REFLECT_ABOVE_WIDTH_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_ABOVE_COUNT"))
            {
                REFLECT_ABOVE_COUNT = obj_unit["REFLECT_ABOVE_COUNT"].toString().toInt();
            }
            if(obj_unit.contains("REFLECT_ABOVE_GAP_M"))
            {
                REFLECT_ABOVE_GAP_M = obj_unit["REFLECT_ABOVE_GAP_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_GROUP_GAP_M"))
            {
                REFLECT_GROUP_GAP_M = obj_unit["REFLECT_GROUP_GAP_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_REFERENCE_WIDTH_M"))
            {
                REFLECT_REFERENCE_WIDTH_M = obj_unit["REFLECT_REFERENCE_WIDTH_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_REFERENCE_HEALTHY_MIN"))
            {
                REFLECT_REFERENCE_HEALTHY_MIN = obj_unit["REFLECT_REFERENCE_HEALTHY_MIN"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_FAR_ABOVE_WIDTH_M"))
            {
                REFLECT_FAR_ABOVE_WIDTH_M = obj_unit["REFLECT_FAR_ABOVE_WIDTH_M"].toString().toDouble();
            }
            if(obj_unit.contains("REFLECT_FAR_BELOW_COUNT"))
            {
                REFLECT_FAR_BELOW_COUNT = obj_unit["REFLECT_FAR_BELOW_COUNT"].toString().toInt();
            }
            if(obj_unit.contains("REFLECT_FAR_BELOW_WIDTH_M"))
            {
                REFLECT_FAR_BELOW_WIDTH_M = obj_unit["REFLECT_FAR_BELOW_WIDTH_M"].toString().toDouble();
            }
            printf(COLOR_WHITE "[CONFIG] REFLECT thr=%.2f gap=%.3fm min_pts=%d ratio=%.2f gap_ratio=%.2f center=%.3fm group_gap=%.3fm ref_width=%.3fm ref_healthy_min=%.2f far_above_w=%.3fm far_below_n=%d far_below_w=%.3fm above_w=%.3fm above_n=%d above_gap=%.3fm below_w=%.3fm below_n=%d below_gap=%.3fm\n" COLOR_WHITE,
                   REFLECT_INTENSITY_THRESHOLD, REFLECT_CLUSTER_GAP_M, REFLECT_MIN_POINTS, REFLECT_MAX_WIDTH_RATIO, REFLECT_MAX_GAP_RATIO,
                   REFLECT_CENTER_WIDTH_M, REFLECT_GROUP_GAP_M,
                   REFLECT_REFERENCE_WIDTH_M, REFLECT_REFERENCE_HEALTHY_MIN, REFLECT_FAR_ABOVE_WIDTH_M, REFLECT_FAR_BELOW_COUNT, REFLECT_FAR_BELOW_WIDTH_M,
                   REFLECT_ABOVE_WIDTH_M, REFLECT_ABOVE_COUNT, REFLECT_ABOVE_GAP_M, REFLECT_BELOW_WIDTH_M, REFLECT_BELOW_COUNT, REFLECT_BELOW_GAP_M);
        }
    }

    {
        QJsonObject obj = obj_root["cam"].toObject();

        {
            int idx = 0;

            QJsonObject obj_unit = obj["orbbec_cam"].toObject();

            for(; idx < orbbec_cam_num; ++idx)
            {
                CAM_TYPE.emplace_back("orbbec");

                QString cam_serial_number = QString("CAM_SERIAL_NUMBER_%1").arg(idx);
                CAM_SERIAL_NUMBER.push_back(obj_unit[cam_serial_number].toString().toStdString());
                std::cout << cam_serial_number.toStdString() << " : " << CAM_SERIAL_NUMBER[idx] << std::endl;
            }

            for(int orbbec_idx = 0; orbbec_idx < cam_sensor_num; ++orbbec_idx)
            {
                QString orbbec_intrinsic = QString("ORBBEC_INTRINSIC_%1").arg(orbbec_idx);
                CAM_INTRINSIC_VECTOR.push_back(string_to_ORBBEC_INTRINSIC(obj_unit[orbbec_intrinsic].toString()));

                std::cout << orbbec_intrinsic.toStdString() << " : ";
                for (size_t i = 0; i < CAM_INTRINSIC_VECTOR[orbbec_idx].size(); ++i)
                {
                    std::cout << CAM_INTRINSIC_VECTOR[orbbec_idx][i];
                    if (i < CAM_INTRINSIC_VECTOR[orbbec_idx].size() -1)
                    {
                        std::cout << ", ";
                    }
                    else
                    {
                        std::cout << "\n";
                    }
                }
            }

            ORBBEC_MAX_HEIGHT = obj_unit["ORBBEC_MAX_HEIGHT"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] ORBBEC_MAX_HEIGHT, %lf\n" COLOR_WHITE, ORBBEC_MAX_HEIGHT);

            ORBBEC_MIN_HEIGHT = obj_unit["ORBBEC_MIN_HEIGHT"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] ORBBEC_MIN_HEIGHT, %lf\n" COLOR_WHITE, ORBBEC_MIN_HEIGHT);

            depth_profile_idx = obj_unit["ORBBEC_DEPTH_PROFILE_INDEX"].toString().toInt();
            printf(COLOR_WHITE "[CONFIG] ORBBEC_DEPTH_PROFILE_INDEX, %d\n" COLOR_WHITE, depth_profile_idx);

            color_profile_idx = obj_unit["ORBBEC_COLOR_PROFILE_INDEX"].toString().toInt();
            printf(COLOR_WHITE "[CONFIG] ORBBEC_COLOR_PROFILE_INDEX, %d\n" COLOR_WHITE, color_profile_idx);

            ORBBEC_VOXEL_SIZE = obj_unit["ORBBEC_VOXEL_SIZE"].toString().toDouble();
            printf(COLOR_WHITE "[CONFIG] ORBBEC_VOXEL_SIZE, %lf\n" COLOR_WHITE, ORBBEC_VOXEL_SIZE);


            // other camera sensor


        }

        {
            QJsonObject obj_unit = obj["calib"].toObject();

            for(int idx = 0; idx < cam_sensor_num; ++idx)
            {
                QString tf_offset_robot_to_cam = QString("TF_OFFSET_ROBOT_TO_CAM_%1").arg(idx);
                TF_OFFSET_ROBOT_TO_CAM.push_back(string_to_TF(obj_unit[tf_offset_robot_to_cam].toString()));
                std::cout << tf_offset_robot_to_cam.toStdString() << "\n" << TF_OFFSET_ROBOT_TO_CAM[idx] << std::endl;
            }

            for(int idx = 0; idx < cam_sensor_num; ++idx)
            {
                QString calib_tf_robot_to_cam = QString("CALIB_TF_ROBOT_TO_CAM_%1").arg(idx);
                Eigen::Matrix4d calib_tf_origin_to_cam = TF_ROBOT_TO_CAM[idx] * TF_OFFSET_ROBOT_TO_CAM[idx];

                CALIB_TF_ROBOT_TO_CAM.push_back(calib_tf_origin_to_cam);

                std::cout << calib_tf_robot_to_cam.toStdString() << "\n" << calib_tf_origin_to_cam << std::endl;
            }

            // TF_OFFSET_ROBOT_TO_LDIAR_ALL = string_to_TF(obj_unit["TF_OFFSET_ROBOT_TO_LDIAR_ALL"].toString());
            // std::cout << "TF_OFFSET_ROBOT_TO_LDIAR_ALL : \n" << TF_OFFSET_ROBOT_TO_LDIAR_ALL << std::endl;
        }
    }

    {
        QJsonObject obj_unit = obj_root["charuco"].toObject();

        CHARUCO_SQUARES_COLUMN = obj_unit["CHARUCO_SQUARES_COLUMN"].toString().toInt();
        printf(COLOR_WHITE "[CONFIG] CHARUCO_SQUARES_COLUMN, %d\n" COLOR_WHITE, CHARUCO_SQUARES_COLUMN);

        CHARUCO_SQUARES_ROW = obj_unit["CHARUCO_SQUARES_ROW"].toString().toInt();
        printf(COLOR_WHITE "[CONFIG] CHARUCO_SQUARES_ROW, %d\n" COLOR_WHITE, CHARUCO_SQUARES_ROW);

        CHARUCO_SQUARES_LENGTH = obj_unit["CHARUCO_SQUARES_LENGTH"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] CHARUCO_SQUARES_LENGTH, %f\n" COLOR_WHITE, CHARUCO_SQUARES_LENGTH);

        CHARUCO_MARKER_LENGTH = obj_unit["CHARUCO_MARKER_LENGTH"].toString().toDouble();
        printf(COLOR_WHITE "[CONFIG] CHARUCO_MARKER_LENGTH, %f\n" COLOR_WHITE, CHARUCO_MARKER_LENGTH);

        ARUCO_MARKER_DICTIONARY = string_to_CHARUCO_DICT(obj_unit["ARUCO_MARKER_DICTIONARY"].toString());
        printf(COLOR_WHITE "[CONFIG] ARUCO_MARKER_DICTIONARY, %d\n" COLOR_WHITE, ARUCO_MARKER_DICTIONARY);

        TF_ROBOT_TO_FRONT_BUMPER = string_to_TF(obj_unit["TF_ROBOT_TO_FRONT_BUMPER"].toString());
        std::cout << "TF_ROBOT_TO_FRONT_BUMPER" << "\n" << TF_ROBOT_TO_FRONT_BUMPER << std::endl;

        TF_FRONT_BUMPER_TO_MARKER = string_to_TF(obj_unit["TF_FRONT_BUMPER_TO_MARKER"].toString());
        std::cout << "TF_FRONT_BUMPER_TO_MARKER" << "\n" << TF_FRONT_BUMPER_TO_MARKER << std::endl;
    }

    {
        QJsonObject obj_unit = obj_root["thresholds"].toObject();

        // 키 없으면(구버전 배포 config.json) in-class 기본값(1.0/0.05) 유지 — 없으면 0.0 뒤집어써서
        // 모든 캘리브가 영구 [WARN]/POOR로 표시되는 침묵 회귀 방지
        if(obj_unit.contains("THRESHOLD_INTRINSIC_REPROJ_PX"))
        {
            THRESHOLD_INTRINSIC_REPROJ_PX = obj_unit["THRESHOLD_INTRINSIC_REPROJ_PX"].toString().toDouble();
        }
        printf(COLOR_WHITE "[CONFIG] THRESHOLD_INTRINSIC_REPROJ_PX, %lf\n" COLOR_WHITE, THRESHOLD_INTRINSIC_REPROJ_PX);

        if(obj_unit.contains("THRESHOLD_ICP_FITNESS_M"))
        {
            THRESHOLD_ICP_FITNESS_M = obj_unit["THRESHOLD_ICP_FITNESS_M"].toString().toDouble();
        }
        printf(COLOR_WHITE "[CONFIG] THRESHOLD_ICP_FITNESS_M, %lf\n" COLOR_WHITE, THRESHOLD_ICP_FITNESS_M);

        if(obj_unit.contains("THRESHOLD_REPEAT_YAW_DEG"))
        {
            THRESHOLD_REPEAT_YAW_DEG = obj_unit["THRESHOLD_REPEAT_YAW_DEG"].toString().toDouble();
        }
        if(obj_unit.contains("THRESHOLD_REPEAT_TRANS_MM"))
        {
            THRESHOLD_REPEAT_TRANS_MM = obj_unit["THRESHOLD_REPEAT_TRANS_MM"].toString().toDouble();
        }
        printf(COLOR_WHITE "[CONFIG] THRESHOLD_REPEAT yaw %lf deg, trans %lf mm\n" COLOR_WHITE,
               THRESHOLD_REPEAT_YAW_DEG, THRESHOLD_REPEAT_TRANS_MM);
    }



    // 타입 목록(sick/orbbec 대수 합)과 SENSOR_NUM 불일치 시 소비자 쪽 OOB → 작은 쪽으로 클램프
    if((int)LIDAR_TYPE.size() < lidar_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] LIDAR_SENSOR_NUM(%d) > type entries(%d), clamped\n" COLOR_WHITE,
               lidar_sensor_num, (int)LIDAR_TYPE.size());
        lidar_sensor_num = (int)LIDAR_TYPE.size();
    }
    if((int)CAM_TYPE.size() < cam_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] CAM_SENSOR_NUM(%d) > type entries(%d), clamped\n" COLOR_WHITE,
               cam_sensor_num, (int)CAM_TYPE.size());
        cam_sensor_num = (int)CAM_TYPE.size();
    }

    load_slamnav2_lidar_config();

    config_is_load = true;
    config_file.close();
    printf(COLOR_WHITE "[CONFIG] %s, load successed\n" COLOR_WHITE, config_path.toLocal8Bit().data());
}

// slamnav2 실배포 config에서 이 로봇의 실제 라이다 IP/TF를 가져와 app_calib 자체 값 위에 덮어씀
// (로봇마다 수동으로 TF를 복사/동기화할 필요 없애기 위함, 08-06 사용자 요청).
// common.json의 ROBOT_MODEL로 모델 폴더를 찾고, 그 config.json의 lidar_2d_config[]를 읽는다.
// slamnav2 미설치 dev 머신 등에서는 파일이 없으니 조용히 스킵 — app_calib 자체 config.json 값 유지.
void CONFIG::load_slamnav2_lidar_config(void)
{
    QString common_path = QDir::homePath() + "/slamnav2/config/common.json";
    QFile common_file(common_path);
    if(!common_file.exists() || !common_file.open(QIODevice::ReadOnly))
    {
        printf(COLOR_WHITE "[CONFIG] slamnav2 common.json not found (%s) - app_calib 자체 라이다 설정 유지\n" COLOR_WHITE,
               common_path.toLocal8Bit().data());
        return;
    }
    QJsonDocument common_doc = QJsonDocument::fromJson(common_file.readAll());
    common_file.close();

    QString robot_model = common_doc.object()["ROBOT_MODEL"].toString();
    if(robot_model.isEmpty())
    {
        printf(COLOR_YELLOW "[CONFIG] slamnav2 common.json has no ROBOT_MODEL - skip\n" COLOR_WHITE);
        return;
    }
    ROBOT_MODEL = robot_model.toStdString(); // 상태바 표시용 (08-19)

    QString model_config_path = QDir::homePath() + "/slamnav2/config/" + robot_model + "/config.json";
    QFile model_file(model_config_path);
    if(!model_file.exists() || !model_file.open(QIODevice::ReadOnly))
    {
        printf(COLOR_YELLOW "[CONFIG] slamnav2 model config not found (%s) - skip\n" COLOR_WHITE,
               model_config_path.toLocal8Bit().data());
        return;
    }
    QJsonDocument model_doc = QJsonDocument::fromJson(model_file.readAll());
    model_file.close();

    QJsonArray lidar_2d_array = model_doc.object()["lidar_2d_config"].toArray();
    int n = std::min((int)lidar_2d_array.size(), lidar_sensor_num);
    for(int idx = 0; idx < n; ++idx)
    {
        QJsonObject entry = lidar_2d_array[idx].toObject();
        QString ip = entry["IP"].toString();
        QString tf_str = entry["TF"].toString();

        if(!ip.isEmpty())
        {
            LIDAR_IP_ADDRESS[idx] = ip.toStdString();
        }
        if(!tf_str.isEmpty())
        {
            TF_ROBOT_TO_LDIAR[idx] = string_to_TF(tf_str);
        }
        printf(COLOR_WHITE "[CONFIG] slamnav2(%s) lidar_2d_config[%d] IP=%s TF=%s -> 적용됨\n" COLOR_WHITE,
               robot_model.toLocal8Bit().data(), idx, ip.toLocal8Bit().data(), tf_str.toLocal8Bit().data());
    }
}




void CONFIG::save_config()
{
    std::lock_guard<std::mutex> lock(config_mtx);

    QFile config_file(config_path);
    if(!config_file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        printf(COLOR_RED "[CONFIG - save_config] Couldn't open config file for reading.\n" COLOR_WHITE);
        return;
    }

    QString data;
    {
        QTextStream in(&config_file);
        data = in.readAll();
        config_file.close();
    }

    // 저장 전 타임스탬프 백업: 잘못된 servo 결과를 커밋해도 되돌릴 수 있게 (레퍼런스 툴 공통 관행)
    QString backup_path = config_path + "." + QDateTime::currentDateTime().toString("yyyyMMdd_hhmmss") + ".bak";
    QFile::copy(config_path, backup_path);


    // lidar
    // replace TF_OFFSET_ROBOT_TO_LIDAR
    for(int i = 0; i < lidar_sensor_num; ++i)
    {
        QString key = QString("TF_OFFSET_ROBOT_TO_LIDAR_%1").arg(i);
        Eigen::Vector6d val = TF_to_ZYX(TF_OFFSET_ROBOT_TO_LDIAR[i]);
        QString val_str = QString("%1,%2,%3,%4,%5,%6")
                .arg(val[0]).arg(val[1]).arg(val[2])
                .arg(val[3]*R2D).arg(val[4]*R2D).arg(val[5]*R2D);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }

    // replace CALIB_TF_ROBOT_TO_LIDAR
    for(int i = 0; i < lidar_sensor_num; ++i)
    {
        QString key = QString("CALIB_TF_ROBOT_TO_LIDAR_%1").arg(i);
        Eigen::Vector6d val = TF_to_ZYX(CALIB_TF_ROBOT_TO_LDIAR[i]);
        QString val_str = QString("%1,%2,%3,%4,%5,%6")
            .arg(val[0]).arg(val[1]).arg(val[2])
            .arg(val[3]*R2D).arg(val[4]*R2D).arg(val[5]*R2D);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }

    // replace TF_OFFSET_ROBOT_TO_LDIAR_ALL
    {
        QString key = "TF_OFFSET_ROBOT_TO_LDIAR_ALL";
        Eigen::Vector6d val = TF_to_ZYX(TF_OFFSET_ROBOT_TO_LDIAR_ALL);
        QString val_str = QString("%1,%2,%3,%4,%5,%6")
            .arg(val[0]).arg(val[1]).arg(val[2])
            .arg(val[3]*R2D).arg(val[4]*R2D).arg(val[5]*R2D);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }


    // cam
    // ORBBEC_INTRINSIC
    for(int i = 0; i < cam_sensor_num; ++i)
    {
        QString key = QString("ORBBEC_INTRINSIC_%1").arg(i);
        std::array<double, 12> arr = CAM_INTRINSIC_VECTOR[i];

        QString val_str = QString("%1,%2,%3,%4,%5,%6,%7,%8,%9,%10,%11,%12")
                .arg(arr[0]).arg(arr[1]).arg(arr[2])
                .arg(arr[3]).arg(arr[4]).arg(arr[5])
                .arg(arr[6]).arg(arr[7]).arg(arr[8])
                .arg(arr[9]).arg(arr[10]).arg(arr[11]);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }

    // TF_OFFSET_ROBOT_TO_CAM
    for(int i = 0; i < cam_sensor_num; ++i)
    {
        QString key = QString("TF_OFFSET_ROBOT_TO_CAM_%1").arg(i);
        Eigen::Vector6d val = TF_to_ZYX(TF_OFFSET_ROBOT_TO_CAM[i]);
        QString val_str = QString("%1,%2,%3,%4,%5,%6")
            .arg(val[0]).arg(val[1]).arg(val[2])
            .arg(val[3]*R2D).arg(val[4]*R2D).arg(val[5]*R2D);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }

    // CALIB_TF_ROBOT_TO_CAM
    for(int i = 0; i < cam_sensor_num; ++i)
    {
        QString key = QString("CALIB_TF_ROBOT_TO_CAM_%1").arg(i);
        Eigen::Vector6d val = TF_to_ZYX(CALIB_TF_ROBOT_TO_CAM[i]);
        QString val_str = QString("%1,%2,%3,%4,%5,%6")
            .arg(val[0]).arg(val[1]).arg(val[2])
            .arg(val[3]*R2D).arg(val[4]*R2D).arg(val[5]*R2D);

        QRegularExpression re(QString(R"("%1"\s*:\s*".*?")").arg(key));
        data.replace(re, QString("\"%1\": \"%2\"").arg(key, val_str));
    }


    if(!config_file.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        printf(COLOR_RED "[CONFIG] Couldn't open config file for writing.\n" COLOR_WHITE);
        return;
    }

    QTextStream out(&config_file);
    out << data;
    config_file.close();

    printf(COLOR_WHITE "[CONFIG] Successfully saved config.\n" COLOR_WHITE);
}



// robot
const bool CONFIG::is_load()
{
    return config_is_load;
}

double& CONFIG::get_robot_size_x(int idx)
{
    return ROBOT_SIZE_X[idx];
}

double& CONFIG::get_robot_size_y(int idx)
{
    return ROBOT_SIZE_Y[idx];
}

double& CONFIG::get_robot_size_z(int idx)
{
    return ROBOT_SIZE_Z[idx];
}

const std::string& CONFIG::get_lidar_host_ip(void)
{
    return SICK_LIDAR_HOST_IP;
}



// lidar
Eigen::Matrix4d CONFIG::get_lidar_origin_tf(int idx)
{
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for lidar origin_tf. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    return TF_ROBOT_TO_LDIAR[idx];
}

Eigen::Matrix4d CONFIG::get_lidar_tf_offset(int idx)
{
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for lidar tf_offset. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    return TF_OFFSET_ROBOT_TO_LDIAR[idx];
}

void CONFIG::set_lidar_tf_offset(int idx, const Eigen::Matrix4d& new_offset)
{
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] Invalid index for ldiar tf_offset. cannot set value.\n" COLOR_WHITE);
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    TF_OFFSET_ROBOT_TO_LDIAR[idx] = new_offset;
}

Eigen::Matrix4d CONFIG::get_lidar_calib_tf(int idx)
{
    // 기존 코드는 범위 검사 전에 cal_ 호출 → 잘못된 idx로 벡터 OOB
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for lidar calib_tf. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    cal_lidar_calib_tf_nolock(idx);
    return CALIB_TF_ROBOT_TO_LDIAR[idx];
}

void CONFIG::set_lidar_calib_tf(int idx, const Eigen::Matrix4d& new_tf)
{
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] Invalid index for lidar calib_tf. cannot set value.\n" COLOR_WHITE);
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    CALIB_TF_ROBOT_TO_LDIAR[idx] = new_tf;
    cal_lidar_calib_tf_nolock(idx);
}

Eigen::Matrix4d CONFIG::get_lidar_tf_offset_all(void)
{
    std::lock_guard<std::mutex> lock(config_mtx);
    return TF_OFFSET_ROBOT_TO_LDIAR_ALL;
}

void CONFIG::set_lidar_tf_offset_all(const Eigen::Matrix4d& new_tf)
{
    std::lock_guard<std::mutex> lock(config_mtx);
    TF_OFFSET_ROBOT_TO_LDIAR_ALL = new_tf;
}

void CONFIG::cal_lidar_calib_tf_nolock(int idx)
{
    CALIB_TF_ROBOT_TO_LDIAR[idx] = TF_ROBOT_TO_LDIAR[idx] * TF_OFFSET_ROBOT_TO_LDIAR[idx];
}

void CONFIG::cal_lidar_calib_tf(int idx)
{
    if(idx < 0 || idx >= lidar_sensor_num)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    cal_lidar_calib_tf_nolock(idx);
}

void CONFIG::cal_lidar_calib_tf_all()
{
    std::lock_guard<std::mutex> lock(config_mtx);
    for(int i =0; i<lidar_sensor_num; ++i)
    {
        cal_lidar_calib_tf_nolock(i);
    }
}

const std::vector<std::string>& CONFIG::get_lidar_type(void)
{
    return LIDAR_TYPE;
}

const std::vector<std::string>& CONFIG::get_lidar_ip()
{
    return LIDAR_IP_ADDRESS;
}

const std::string& CONFIG::get_robot_model()
{
    return ROBOT_MODEL;
}

const double CONFIG::get_sick_lidar_min_range()
{
    return SICK_LIDAR_MIN_RANGE;
}

const double CONFIG::get_sick_lidar_max_range()
{
    return SICK_LIDAR_MAX_RANGE;
}

const double CONFIG::get_sick_lidar_min_angle()
{
    return SICK_LIDAR_MIN_ANGLE;
}

const double CONFIG::get_sick_lidar_max_angle()
{
    return SICK_LIDAR_MAX_ANGLE;
}

const double CONFIG::get_sick_lidar_angle_offset()
{
    return SICK_LIDAR_ANGLE_OFFSET;
}

const double CONFIG::get_sick_lidar_recent_time_limit()
{
    return SICK_LIDAR_RECENT_TIME_LIMIT;
}

double CONFIG::get_calib_corner_wall_x()
{
    return CALIB_CORNER_WALL_X_M;
}

double CONFIG::get_calib_corner_wall_y()
{
    return CALIB_CORNER_WALL_Y_M;
}

double CONFIG::get_reflect_intensity_threshold()
{
    return REFLECT_INTENSITY_THRESHOLD;
}

double CONFIG::get_reflect_cluster_gap_m()
{
    return REFLECT_CLUSTER_GAP_M;
}

int CONFIG::get_reflect_min_points()
{
    return REFLECT_MIN_POINTS;
}

double CONFIG::get_reflect_max_width_ratio()
{
    return REFLECT_MAX_WIDTH_RATIO;
}

double CONFIG::get_reflect_max_gap_ratio()
{
    return REFLECT_MAX_GAP_RATIO;
}

double CONFIG::get_reflect_center_width_m()
{
    return REFLECT_CENTER_WIDTH_M;
}

double CONFIG::get_reflect_below_width_m()
{
    return REFLECT_BELOW_WIDTH_M;
}

int CONFIG::get_reflect_below_count()
{
    return REFLECT_BELOW_COUNT;
}

double CONFIG::get_reflect_below_gap_m()
{
    return REFLECT_BELOW_GAP_M;
}

double CONFIG::get_reflect_above_width_m()
{
    return REFLECT_ABOVE_WIDTH_M;
}

int CONFIG::get_reflect_above_count()
{
    return REFLECT_ABOVE_COUNT;
}

double CONFIG::get_reflect_above_gap_m()
{
    return REFLECT_ABOVE_GAP_M;
}

double CONFIG::get_reflect_group_gap_m()
{
    return REFLECT_GROUP_GAP_M;
}

double CONFIG::get_reflect_reference_width_m()
{
    return REFLECT_REFERENCE_WIDTH_M;
}

double CONFIG::get_reflect_reference_healthy_min()
{
    return REFLECT_REFERENCE_HEALTHY_MIN;
}

double CONFIG::get_reflect_far_above_width_m()
{
    return REFLECT_FAR_ABOVE_WIDTH_M;
}

int CONFIG::get_reflect_far_below_count()
{
    return REFLECT_FAR_BELOW_COUNT;
}

double CONFIG::get_reflect_far_below_width_m()
{
    return REFLECT_FAR_BELOW_WIDTH_M;
}

const std::vector<std::array<std::uint8_t,3>>& CONFIG::get_lidar_point_cloud_color()
{
    return CALIB_POINT_CLOUD_COLOR;
}



// cam
int CONFIG::get_cam_sensor_num()
{
    return cam_sensor_num;
}

Eigen::Matrix4d CONFIG::get_cam_origin_tf(int idx)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for cam origin_tf. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    return TF_ROBOT_TO_CAM[idx];
}

Eigen::Matrix4d CONFIG::get_cam_tf_offset(int idx)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for cam tf_offset. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    return TF_OFFSET_ROBOT_TO_CAM[idx];
}

void CONFIG::set_cam_tf_offset(int idx, const Eigen::Matrix4d& new_offset)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] Invalid index for cam tf_offset. cannot set value.\n" COLOR_WHITE);
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    TF_OFFSET_ROBOT_TO_CAM[idx] = new_offset;
}

Eigen::Matrix4d CONFIG::get_cam_calib_tf(int idx)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_YELLOW "[CONFIG] Invalid index for cam calib_tf. Returning identity matrix.\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    cal_cam_calib_tf_nolock(idx);
    return CALIB_TF_ROBOT_TO_CAM[idx];
}

void CONFIG::set_cam_calib_tf(int idx, const Eigen::Matrix4d& new_tf)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] Invalid index for cam calib_tf. cannot set value.\n" COLOR_WHITE);
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    CALIB_TF_ROBOT_TO_CAM[idx] = new_tf;
    cal_cam_calib_tf_nolock(idx);
}

void CONFIG::cal_cam_calib_tf_nolock(int idx)
{
    CALIB_TF_ROBOT_TO_CAM[idx] = TF_ROBOT_TO_CAM[idx] * TF_OFFSET_ROBOT_TO_CAM[idx];
}

void CONFIG::cal_cam_calib_tf(int idx)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    cal_cam_calib_tf_nolock(idx);
}

void CONFIG::cal_cam_calib_tf_all()
{
    std::lock_guard<std::mutex> lock(config_mtx);
    for(int i =0; i<cam_sensor_num; ++i)
    {
        cal_cam_calib_tf_nolock(i);
    }
}

const std::vector<std::string>& CONFIG::get_cam_type(void)
{
    return CAM_TYPE;
}

const std::vector<std::string>& CONFIG::get_cam_serial_number()
{
    return CAM_SERIAL_NUMBER;
}

std::vector<CAM_INTRINSIC> CONFIG::get_orbbec_intrinsic()
{
    std::lock_guard<std::mutex> lock(config_mtx);
    return array_to_ORBBEC_INTRINSIC(CAM_INTRINSIC_VECTOR);
}

void CONFIG::set_orbbec_intrinsic(int idx, CAM_INTRINSIC param)
{
    if(idx < 0 || idx >= cam_sensor_num)
    {
        printf(COLOR_RED "[CONFIG] Invalid index for orbbec intrinsic. cannot set value.\n" COLOR_WHITE);
        return;
    }

    std::lock_guard<std::mutex> lock(config_mtx);
    CAM_INTRINSIC_VECTOR[idx] = ORBBEC_INTRINSIC_to_array(param);
}

double CONFIG::get_orbbec_max_height()
{
    return ORBBEC_MAX_HEIGHT;
}

double CONFIG::get_orbbec_min_height()
{
    return ORBBEC_MIN_HEIGHT;
}

int CONFIG::get_orbbec_depth_profile()
{
    return depth_profile_idx;
}

int CONFIG::get_orbbec_color_profile()
{
    return color_profile_idx;
}

double CONFIG::get_orbbec_voxel_size()
{
    return ORBBEC_VOXEL_SIZE;
}


// charuco

int CONFIG::get_charuco_squares_column()
{
    return CHARUCO_SQUARES_COLUMN;
}

int CONFIG::get_charuco_squares_row()
{
    return CHARUCO_SQUARES_ROW;
}

double CONFIG::get_charuco_squares_length()
{
    return CHARUCO_SQUARES_LENGTH;
}

double CONFIG::get_charuco_marker_length()
{
    return CHARUCO_MARKER_LENGTH;
}

int CONFIG::get_aruco_marker_dictionary()
{
    return ARUCO_MARKER_DICTIONARY;
}

Eigen::Matrix4d CONFIG::get_tf_robot_to_front_bumper()
{
    return TF_ROBOT_TO_FRONT_BUMPER;
}

Eigen::Matrix4d CONFIG::get_tf_front_bumper_to_marker()
{
    return TF_FRONT_BUMPER_TO_MARKER;
}

double CONFIG::get_threshold_intrinsic_reproj_px()
{
    return THRESHOLD_INTRINSIC_REPROJ_PX;
}

double CONFIG::get_threshold_icp_fitness_m()
{
    return THRESHOLD_ICP_FITNESS_M;
}

double CONFIG::get_threshold_repeat_yaw_deg()
{
    return THRESHOLD_REPEAT_YAW_DEG;
}

double CONFIG::get_threshold_repeat_trans_mm()
{
    return THRESHOLD_REPEAT_TRANS_MM;
}

