# 围栏缺陷数据集拆分说明

- 来源：`posun_data.bag`
- Topic：`/iris_0/stereo_camera/left/image_raw`
- 原始数据：1085 帧，约 17 FPS，640×480 RGB
- 抽帧：每 2 帧取 1 帧，共 543 张，等效约 8.5 FPS
- 划分：按时间顺序 70% / 15% / 15%，避免高度相似的相邻帧随机落入不同集合
- 图片：JPEG，质量 95
- `manifest.csv` 保存图片、原始帧号、消息序号和时间戳的对应关系

目录中的 `labels/train`、`labels/val`、`labels/test` 当前为空，供后续生成 YOLO 标注。不要在未检查图片前批量创建空标签文件，因为空标签在训练时表示“确认不存在目标”。

目前只有一条飞行序列，因此测试集只能衡量同一环境后半程的时间泛化能力，不能代表新场景泛化。正式模型评估时，建议额外采集一个独立 bag，并将其全部作为最终测试集。

## Labelme 标注目录

`fence_defect_dataset/labelme_images` 汇总了全部 543 张待标注图片。这里的图片是原拆分目录中文件的硬链接，不会重复占用实际磁盘空间。Labelme 生成的 JSON 应与对应 JPG 保存在该目录；完成标注后，再将 JPG 和同名 JSON 成对划分为 train、val、test。
