# 数据与词典

以下命令在仓库根目录运行，示例解压路径为 `results/datasets`。只想检验一次安装时，可以先运行[快速开始中的 EuRoC 双目演示](../README.md#2-跑出第一条轨迹)。

Ubuntu 上可以用 `sudo apt install -y unzip` 安装 ZIP 解压工具。

## EuRoC MH_01_easy

从 ETH Research Collection 的 **Machine Hall Datasets** 中取出 `MH_01_easy/MH_01_easy.zip`。TigerVSLAM 直接读解压后的 `mav0` 目录。 [EuRoC 官方下载页面](https://projects.asl.ethz.ch/datasets/euroc-mav/)

```bash
mkdir -p results/datasets/MH_01_easy
unzip /path/to/MH_01_easy.zip -d results/datasets/MH_01_easy
MH01="$PWD/results/datasets/MH_01_easy/mav0"
ls "$MH01"/cam{0,1}/data.csv
```

### EuRoC Qt 演示短序列

从解压后的 `mav0` 提取一段约 6 秒的双目数据。默认从配对帧下标 1040 开始，保留 120 对原图、两侧的原始纳秒时间戳与标定，以及这一时段附近的参考位姿。

```bash
MH01="$PWD/results/datasets/MH_01_easy/mav0"
python3 scripts/prepare_euroc_demo.py "$MH01"
```

默认写入 `data/demo/euroc_mh01/mav0`，约 84 MiB。该目录保留为本地数据，不进入 Git 或 Docker 构建上下文。已有短序列时可直接播放，也可用 `--start`、`--frames` 和 `--output` 提取另一段。ETH 将数据标为受版权保护、允许非商业使用。 [ETH 数据权利声明](https://www.research-collection.ethz.ch/items/bcaf173e-5dac-484b-bc37-faf97a594f1f)

## KITTI 00

下载 **odometry data set (grayscale)**，解压 `dataset/sequences/00`。仓库的适配器提供时间戳索引、标定和参考轨迹。用软链接接入两侧 PNG，图像文件名须与各自的 `data.csv` 一致。 [KITTI Odometry 官方下载页面](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)

```bash
mkdir -p results/datasets/kitti
unzip /path/to/data_odometry_gray.zip 'dataset/sequences/00/*' -d results/datasets/kitti
kitti00="$PWD/results/datasets/kitti/dataset/sequences/00"
test -f "$kitti00/image_0/000000.png" && test -f "$kitti00/image_1/000000.png" \
  && ln -sfnT "$kitti00/image_0" data/adapters/kitti00/mav0/cam0/data \
  && ln -sfnT "$kitti00/image_1" data/adapters/kitti00/mav0/cam1/data
```

## TUM VI corridor4

从 **Euroc/DSO 512x512** 下载 `dataset-corridor4_512_16.tar`。仓库的适配器提供时间戳、曝光、标定、IMU、参考轨迹和真值覆盖区间。正式评估时按 `state_groundtruth_estimate0/coverage.csv` 使用分段真值。 [TUM VI 官方下载及数据许可](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset)

```bash
mkdir -p results/datasets/tumvi
tar -xf /path/to/dataset-corridor4_512_16.tar -C results/datasets/tumvi
corridor4="$PWD/results/datasets/tumvi/dataset-corridor4_512_16/mav0"
test -f "$corridor4/cam0/data/1520621175986840704.png" \
  && test -f "$corridor4/cam1/data/1520621175986840704.png" \
  && ln -sfnT "$corridor4/cam0/data" data/adapters/tumvi_corridor4/mav0/cam0/data \
  && ln -sfnT "$corridor4/cam1/data" data/adapters/tumvi_corridor4/mav0/cam1/data
```

## 回环词典

`vocabulary/orb_vocab.fbow` 与 FBoW 上游的 `vocabularies/orb_mur.fbow` 的 SHA-256 一致。词典的训练来源和单独再分发条款仍待确认。 [FBoW 上游词典目录](https://github.com/rmsalinas/fbow/tree/master/vocabularies)

```bash
(cd data/vocabulary && sha256sum -c SHA256SUMS)
```

## 随仓库分发的素材

`adapters/` 中的 KITTI 00 和 TUM VI corridor4 元数据来自上述数据集。仓库的两段演示视频和动图分别录制自 EuRoC MH_01 与 TUM VI corridor4 的 Qt 运行界面。素材和派生元数据的发布授权需按其来源分别确认。`assets/logo.png` 和 `data/` 下三张截图的来源与授权记录仍待补充。
