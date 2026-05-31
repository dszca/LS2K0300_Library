# AprilTag 数据集批处理工具

这个工具目录整理自 `NCNN模型推理资料/4、数据集批处理`，作用是把你的分类图片批量透视贴到 AprilTag 背景图指定区域里，生成更接近板端实拍视角的新数据集。

## 用途
- 扩充训练集
- 模拟板端识别时的透视形变与背景场景
- 保持原类别目录结构不变

## 目录约定
默认使用脚本同级目录下这三个文件夹：
- `数据集图片/`
- `apriltag图片/`
- `数据集图片_映射apriltag/`

也可以在命令行里手动改路径。

## 主要脚本
- `map_dataset_to_apriltag.py`
  - 推荐入口，直接运行它即可
- `map_dataset_to_apriltag_preview.py`
  - 核心实现：检测 AprilTag、做透视贴图、批量输出
- `detect_apriltag_id0.py`
  - 检查背景图里是否能识别到 `id=0` 的 AprilTag，并画出边框

## 运行示例
```bash
cd project/code/apriltag_dataset_tools
python3 map_dataset_to_apriltag.py \
  --dataset-dir 数据集图片 \
  --tag-dir apriltag图片 \
  --output-dir 数据集图片_映射apriltag \
  --tag-family tag16h5 \
  --tag-id 0
```

## 依赖
```bash
python3 -m pip install -r requirements.txt
```

## 对整车主流程的影响
这个目录只服务于离线数据集制作，不参与：
- 摄像头采集
- 循迹
- PID 控制
- 板端 NCNN 推理
- TCP 图传

所以你可以单独使用，不会影响当前小车工程运行逻辑。
