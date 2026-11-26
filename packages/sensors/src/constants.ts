/**
 * 传感器常量（全部带单位与来源）。
 * 噪声密度单位含 √Hz：离散采样 σ_sample = 密度 × √(采样率)。
 * 磁场使用 µT（SI 词头倍数，1 µT = 1e-6 T），全链路统一。
 * 标注「标定初值」的参数为公开量级初值，M1 实测标定（沿用 spec §5.9 纪律）。
 */

/** IMU 采样率，Hz（任务规格） */
export const IMU_FREQUENCY_HZ = 400;
/** 加速度计白噪声密度，m/s²/√Hz（任务规格；MPU9250 级 datasheet 量级） */
export const ACCELEROMETER_NOISE_DENSITY = 0.02;
/** 陀螺白噪声密度，rad/s/√Hz（任务规格） */
export const GYROSCOPE_NOISE_DENSITY = 0.001;
/** 零偏一阶随机游走密度，(m/s²)/√s 与 (rad/s)/√s（任务规格） */
export const BIAS_RANDOM_WALK_DENSITY = 1e-4;
/** 开机零偏均匀分布界限 ±，m/s² 与 rad/s（任务规格） */
export const TURN_ON_BIAS_LIMIT = 0.02;

/** 磁力计采样率，Hz */
export const MAGNETOMETER_FREQUENCY_HZ = 100;
/** 磁力计白噪声标准差，µT（任务规格） */
export const MAGNETOMETER_NOISE_STD = 0.5;
/** 参考地磁场幅值，µT（WMM 中纬度典型量级；标定初值） */
export const MAGNETIC_FIELD_MAGNITUDE = 50;
/** 参考磁倾角，rad（中纬度典型 ≈60°；标定初值） */
export const MAGNETIC_INCLINATION = (60 * Math.PI) / 180;

/** 气压计采样率，Hz */
export const BAROMETER_FREQUENCY_HZ = 50;
/** 气压高度白噪声标准差，m（任务规格） */
export const BAROMETER_NOISE_STD = 0.3;
/** 慢变一阶马尔可夫时间常数，s（标定初值） */
export const BAROMETER_MARKOV_TIME_CONSTANT = 100;
/** 慢变马尔可夫平稳标准差，m（标定初值） */
export const BAROMETER_MARKOV_STD = 0.1;
/** 温度漂移速率，m/s（标定初值；0.03 m/min 量级） */
export const BAROMETER_TEMPERATURE_DRIFT_RATE = 0.0005;

/** GPS 采样率，Hz */
export const GPS_FREQUENCY_HZ = 5;
/** GPS 水平白噪声标准差，m（任务规格） */
export const GPS_NOISE_STD_XY = 0.5;
/** GPS 垂直白噪声标准差，m（任务规格） */
export const GPS_NOISE_STD_Z = 1.0;
/** GPS 多普勒速度水平白噪声标准差，m/s（u-blox 级公开量级；标定初值） */
export const GPS_VELOCITY_NOISE_STD_XY = 0.1;
/** GPS 多普勒速度垂直白噪声标准差，m/s（标定初值） */
export const GPS_VELOCITY_NOISE_STD_Z = 0.2;
/** 多路径一阶马尔可夫时间常数，s（标定初值） */
export const GPS_MULTIPATH_TIME_CONSTANT = 30;
/** 多路径平稳标准差，m（标定初值） */
export const GPS_MULTIPATH_STD = 0.1;

/** 相机帧率，Hz */
export const CAMERA_FREQUENCY_HZ = 30;
export const CAMERA_WIDTH = 640;
export const CAMERA_HEIGHT = 480;
/** 水平视场角，rad（65°，常见航拍相机量级；标定初值） */
export const CAMERA_HORIZONTAL_FOV = (65 * Math.PI) / 180;
/** 相机最大深度，m */
export const CAMERA_MAX_DEPTH = 200;

/** 光流帧率，Hz */
export const OPTICAL_FLOW_FREQUENCY_HZ = 30;
/** 光流角速率白噪声标准差，rad/s（任务规格） */
export const OPTICAL_FLOW_NOISE_STD = 0.02;
/** 光流最低有效高度，m（任务规格） */
export const OPTICAL_FLOW_MIN_ALTITUDE = 0.5;

/** LiDAR 帧率，Hz */
export const LIDAR_FREQUENCY_HZ = 10;
/** LiDAR 射线数（任务规格） */
export const LIDAR_RAY_COUNT = 720;
/** LiDAR 最大量程，m（任务规格） */
export const LIDAR_MAX_RANGE = 50;
/** LiDAR 距离白噪声标准差，m（任务规格） */
export const LIDAR_NOISE_STD = 0.02;