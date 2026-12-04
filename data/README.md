# 数据与词典

- `vocabulary/orb_vocab.fbow` 为原工程在本机使用的 FBoW 词典副本，词典校验值见 `vocabulary/SHA256SUMS`。
- `adapters/kitti00/mav0` 保存 KITTI 00 的时间戳索引、标定和参考轨迹。
- `adapters/tumvi_corridor4/mav0` 保存原始鱼眼 corridor4 的时间戳、曝光、标定、IMU、参考轨迹和真值覆盖区间。图像适配器使用与原工程相同的图像池。
- 两种适配器下的 `cam0/data` 与 `cam1/data` 是指向本地图像池的符号链接。更换数据位置后，用对应图像目录更新这些链接。图像文件名需与各自的 `data.csv` 一致。
- EuRoC MH_01 直接读取外部 `mav0` 目录。TUM VI 参考存在分段覆盖，正式评估应使用 `state_groundtruth_estimate0/coverage.csv`。
