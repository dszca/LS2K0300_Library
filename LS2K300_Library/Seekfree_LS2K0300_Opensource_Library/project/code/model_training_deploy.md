# NCNN 分类模型训练与部署说明（整车工程）

本文档对应当前工程的 **NCNN 分类链路**，已移除原 TFLite 方案。

---

## 1. 工程主链路（和分类相关）

1. `image.cpp` 采集图像、循迹、红块/中心 ROI 获取  
2. `main.cpp` 在循环内触发推理（或 `--infer-image` 单图测试）  
3. `ncnn_runtime.cpp` 执行 NCNN 推理，输出：
   - 小类索引/名称
   - 三大类编号（0 武器 / 1 补给 / 2 交通）
   - 置信度
4. `update_big_class_flags()` 写入任务标志，`xunxian_celue()` 执行左绕/右绕/直行策略

其中颜色链路要特别注意：
- `image.cpp` / OpenCV 采到的 `frame`、`frame2` 默认是 **BGR**
- `train_model.py` 用 `torchvision/ImageFolder` 训练，读图语义是 **RGB**
- `ncnn_runtime.cpp` 已在板端入口统一做 **`BGR -> RGB`**，再按训练时的 `mean/std` 归一化

这三处现在已经对齐，后面不要再手动改成别的通道顺序。

---

## 2. 数据集组织（建议）

你当前工程里原始数据目录是：
- `dataset`
- `dataset_roi`

这两个目录里混有“小类目录 + 三大类目录”，训练前建议先统一整理为三大类。

另外，当前 `roi_extract.py` 已经对齐板端 `image.cpp` 的红块 ROI 逻辑：
- 先缩放到 `160x120` 检测红块
- 用 OTSU 二值图找红块上沿 `黑-白-白` 跳变
- 使用 BGR 纯红阈值确认黑点侧为红块
- 用红块上沿第一个/最后一个点计算斜率
- 按倾斜 ROI 透视拉正后缩放到 `48x48`

这样训练集 ROI 和板端实时推理 ROI 更一致。

### 2.0 一键整理为 NCNN 三大类目录（推荐先做）

脚本：`code/prepare_ncnn_dataset.py`

```bash
# 在工程根目录执行
python3 code/prepare_ncnn_dataset.py --src-root dataset --dst-root dataset_ncnn --clean
python3 code/prepare_ncnn_dataset.py --src-root dataset_roi --dst-root dataset_roi_ncnn --clean
```

输出目录会变成：

```text
dataset_ncnn/
  train/{weapon,supply,vehicle}
  val/{weapon,supply,vehicle}
  test/{weapon,supply,vehicle}

dataset_roi_ncnn/
  train/{weapon,supply,vehicle}
  val/{weapon,supply,vehicle}
  test/{weapon,supply,vehicle}
```

> 脚本会自动把小类并入三大类，并给文件名加原小类前缀，避免重名覆盖。

### 2.1 离线增强训练集（推荐）

脚本：`code/augment_dataset.py`

作用：
- 只增强 `train` 集
- `val/test` 原样复制，不做增强
- 默认增强项包括：小角度旋转、亮度/对比度、gamma、轻微模糊、轻微噪声

推荐在 `dataset_roi` 上先做增强，再整理成 NCNN 三大类目录：

```bash
python3 code/augment_dataset.py --src-root dataset_roi --dst-root dataset_roi_aug --clean
python3 code/prepare_ncnn_dataset.py --src-root dataset_roi_aug --dst-root dataset_roi_aug_ncnn --clean
```

如果你希望直接对原始大类目录增强，也可以：

```bash
python3 code/augment_dataset.py --src-root dataset_roi_ncnn --dst-root dataset_roi_ncnn_aug --clean
```

常用参数：
- `--copies 3`
  每张训练图额外生成 3 张增强图
- `--angle-limit 12`
  旋转角度上限，单位度
- `--brightness-delta 24`
  亮度扰动上限
- `--flip-prob 0.0`
  默认关闭水平翻转，避免数字/字母类被翻坏

### 2.2 在线增强（训练脚本内置）

`train_model.py` 本身还带在线增强：
- 随机水平翻转
- 随机旋转
- `ColorJitter`
- 可选 `RandomErasing`

建议做法：
- 先用 `augment_dataset.py` 做一轮温和的离线增强，扩充训练样本数量
- 再用 `train_model.py` 的在线增强继续提升随机性
- 不要把参数调得过大，否则会把 ROI 图像增强得偏离板端真实分布

说明：
- 当前脚本默认 `--random-erasing-p 0.0`，这是为了和 `NCNN模型推理资料` 里的官方训练基线保持一致
- 如果你后面要继续做复杂背景鲁棒性增强，再手动加 `--random-erasing-p 0.25`

### 2.3 三大类训练（推荐）

```text
dataset_big3/
  weapon/
    xxx.jpg
  supply/
    yyy.jpg
  vehicle/
    zzz.jpg
```

> 也支持任意类别名；最终顺序以训练后 `labels.txt` 为准。

### 2.4 17 小类训练（可选）

如果你要保留小类显示，也可按小类目录训练。  
板端最终仍映射到三大类（通过标签名映射）。

---

## 3. 训练脚本（已切换 NCNN 路线）

脚本：`code/train_model.py`

核心输出：
- `artifacts_ncnn/best_model.pt`
- `artifacts_ncnn/model.onnx`
- `artifacts_ncnn/labels.txt`
- `artifacts_ncnn/metrics.json`
- `model_ncnn.labels.txt`（部署标签）

### 3.1 基本训练

```bash
python3 code/train_model.py \
  --data-root dataset_roi_aug_ncnn \
  --split-mode fixed \
  --out-dir artifacts_ncnn \
  --img-size 48 \
  --batch-size 64 \
  --epochs 120 \
  --num-workers 0
```

如果你暂时不做离线增强，也可以继续用：

```bash
python3 code/train_model.py \
  --data-root dataset_roi_ncnn \
  --split-mode fixed \
  --out-dir artifacts_ncnn \
  --img-size 48 \
  --batch-size 64 \
  --epochs 120 \
  --num-workers 0
```

### 3.2 训练后直接尝试导出 NCNN

需要系统里有 `onnx2ncnn`：

```bash
python3 code/train_model.py \
  --data-root dataset_roi_ncnn \
  --split-mode fixed \
  --convert-ncnn \
  --deploy-prefix model_ncnn
```

导出成功后会得到：
- `model_ncnn.param`
- `model_ncnn.bin`
- `model_ncnn.labels.txt`

`onnx2ncnn` 查找顺序：
1. `--onnx2ncnn` 指定路径  
2. `project/deps/ncnn/install/bin/onnx2ncnn`  
3. 系统 `PATH`

---

## 4. 板端模型文件约定

默认路径（主程序）：
- `/home/root/model_ncnn.param`
- `/home/root/model_ncnn.bin`
- `/home/root/model_ncnn.labels.txt`

`labels` 文件要求：
- 每行一个类别
- 顺序必须与训练输出索引一致
- 不要手改顺序

---

## 5. 编译与上传（已改 NCNN 链路）

脚本：`user/build.sh`

行为：
1. 自动解压 `code/NCNN模型推理资料/5、开源库NCNN库文件/install.tar.xz` 到 `project/deps/ncnn/install`
2. CMake 使用 `USE_NCNN_INFER=ON`
3. 上传 `project` 可执行文件
4. 上传 `libncnn.so*`
5. 若存在，上传 `model_ncnn.param/.bin/.labels.txt`

命令：

```bash
cd project/user
USE_NCNN_INFER=1 ./build.sh
```

---

## 6. 板端测试

### 6.1 单图推理（推荐先做）

```bash
cd /home/root
./project --infer-image /home/root/test.png --model /home/root/model_ncnn.param
```

### 6.2 在线推理（循迹+分类）

直接运行：

```bash
./project
```

---

## 7. 常见问题

1. **输出总是错位**
   - 先检查 `model_ncnn.labels.txt` 是否和训练产物一致  
   - 不要手工重排标签

2. **`ncnn_init failed`**
   - 检查 `.param/.bin` 是否都在 `/home/root`
   - 检查 `libncnn.so*` 是否上传成功

3. **单图模式还能进摄像头循环**
   - 检查参数是否拼写正确：`--infer-image`

---

## 8. 当前方案与旧方案区别

- 旧：TensorFlow/TFLite（已移除）
- 新：PyTorch 训练 + ONNX + NCNN 推理
- 目标：减少运行时依赖、简化板端部署、保持小模型高速推理
