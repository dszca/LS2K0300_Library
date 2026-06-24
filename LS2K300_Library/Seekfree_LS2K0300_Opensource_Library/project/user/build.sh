#!/bin/bash
# 脚本功能：清理out目录无关文件 -> cmake编译 -> 编译项目 -> 上传目标文件到远程设备

export PATH=/opt/ls_2k0300_env/loongson-gnu-toolchain-8.3-x86_64-loongarch64-linux-gnu-rc1.6/bin:$PATH

# ===================== 核心配置区（可根据需要修改，一目了然） =====================
WORK_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"  # 脚本所在绝对路径（关键修复）
OUT_DIR="${WORK_DIR}/../out"                              # out目录绝对路径
USER_DIR="${WORK_DIR}/../user"                            # user目录绝对路径
REMOTE_IP="192.168.137.253"                                  # 远程设备IP
REMOTE_USER="root"                                        # 远程登录用户
REMOTE_PATH="/home/root/"                                 # 远程上传路径
MAKE_JOBS=24                                              # make编译线程数
RESERVE_FILE="本文件夹作用.txt"                            # 保留的文件，不删除

# ===================== 全局通用函数（复用性强，减少冗余代码） =====================
# 错误退出函数：打印错误信息 + 退出脚本（退出码1）
error_exit() {
    echo -e "\033[31m[ERROR] $1\033[0m"
    exit 1
}

# 成功提示函数：打印普通成功信息
info_echo() {
    echo -e "\033[32m[INFO] $1\033[0m"
}

# 原子上传函数：先传到远程临时文件，再用 mv 覆盖目标，避免目标程序正在运行时出现 Text file busy
upload_file_atomic() {
    local src_file="$1"                                      # 本地待上传文件绝对路径
    local remote_dir="$2"                                    # 远程目录，要求以 / 结尾
    local remote_name="$3"                                   # 远程最终文件名
    local remote_tmp="${remote_dir}.${remote_name}.upload"   # 远程临时文件路径：与最终文件同目录，保证 mv 为原子替换
    local remote_dst="${remote_dir}${remote_name}"           # 远程最终文件路径

    scp "${src_file}" "${REMOTE_USER}@${REMOTE_IP}:${remote_tmp}" || return 1
    ssh "${REMOTE_USER}@${REMOTE_IP}" "mv -f '${remote_tmp}' '${remote_dst}'" || return 1
}

# ===================== 脚本主逻辑 =====================
# 1. 进入out目录并校验（修复原脚本cd相对路径的致命bug）
info_echo "准备进入目录: ${OUT_DIR}"
cd "${OUT_DIR}" || error_exit "无法进入 ${OUT_DIR} 目录，请检查目录是否存在！"

# 2. 清理out目录下所有内容，仅保留指定文件（修复原脚本错误的校验逻辑）
info_echo "开始清理当前目录，仅保留 ${RESERVE_FILE}"
find . -mindepth 1 ! -name "${RESERVE_FILE}" -exec rm -rf {} + || error_exit "目录清理失败，请检查目录权限！"

# 3. 执行cmake编译，生成Makefile并校验执行结果
info_echo "执行cmake编译: cmake ${USER_DIR}"
# 可选开关：默认启用 NCNN 推理编译，导出 USE_NCNN_INFER=0 可关闭
CMAKE_EXTRA_ARGS=()

USE_NCNN="${USE_NCNN_INFER:-1}"
if [ "${USE_NCNN}" = "1" ]; then
    NCNN_ARCHIVE="${WORK_DIR}/../code/NCNN模型推理资料/5、开源库NCNN库文件/install.tar.xz"
    NCNN_BASE_DIR="${WORK_DIR}/../deps/ncnn"
    NCNN_ROOT="${NCNN_BASE_DIR}/install"
    if [ ! -f "${NCNN_ROOT}/lib/libncnn.so" ]; then
        [ -f "${NCNN_ARCHIVE}" ] || error_exit "未找到 NCNN 依赖压缩包: ${NCNN_ARCHIVE}"
        info_echo "首次解压 NCNN 依赖到 ${NCNN_BASE_DIR}"
        mkdir -p "${NCNN_BASE_DIR}" || error_exit "无法创建目录: ${NCNN_BASE_DIR}"
        tar -xJf "${NCNN_ARCHIVE}" -C "${NCNN_BASE_DIR}" || error_exit "NCNN 依赖解压失败"
    fi
    CMAKE_EXTRA_ARGS+=("-DUSE_NCNN_INFER=ON" "-DNCNN_ROOT=${NCNN_ROOT}")
else
    CMAKE_EXTRA_ARGS+=("-DUSE_NCNN_INFER=OFF")
fi
cmake "${USER_DIR}" "${CMAKE_EXTRA_ARGS[@]}" || error_exit "cmake 编译失败，请检查CMakeLists.txt或编译依赖！"

# 4. 执行make多线程编译，核心编译步骤
info_echo "cmake执行成功，开始执行 make -j${MAKE_JOBS} 编译项目..."
make -j${MAKE_JOBS} || error_exit "make 编译失败，编译日志如上！"

# 5. 获取上级目录名称（原逻辑保留，优化写法更健壮）
parent_dir_name=$(basename "$(dirname "$(pwd)")")
info_echo "待上传文件/目录：${parent_dir_name}"

# 6. SCP上传文件到远程设备，-O 兼容老版本openssh，增加上传校验
info_echo "开始上传文件到 ${REMOTE_USER}@${REMOTE_IP}:${REMOTE_PATH}"
upload_file_atomic "${parent_dir_name}" "${REMOTE_PATH}" "${parent_dir_name}" || error_exit "文件上传失败，请检查网络/远程权限/远程程序占用情况！"

# 6.1 （可选）如果启用了 NCNN 推理，把运行时库一并上传到同目录
if [ "${USE_NCNN}" = "1" ]; then
    NCNN_LIB_DIR="${WORK_DIR}/../deps/ncnn/install/lib"
    if [ -d "${NCNN_LIB_DIR}" ]; then
        mapfile -t NCNN_SO_LIST < <(find "${NCNN_LIB_DIR}" -maxdepth 1 -name "libncnn.so*" | sort)
        if [ "${#NCNN_SO_LIST[@]}" -gt 0 ]; then
            info_echo "检测到 ${#NCNN_SO_LIST[@]} 个 NCNN 运行时库，开始上传到 ${REMOTE_PATH}"
            for so_file in "${NCNN_SO_LIST[@]}"; do
                upload_file_atomic "${so_file}" "${REMOTE_PATH}" "$(basename "${so_file}")" || error_exit "NCNN 库上传失败，请检查网络/远程权限！"
            done
        else
            info_echo "NCNN 库目录存在但未找到 libncnn.so*（跳过上传）"
        fi
    else
        info_echo "未找到 NCNN 库目录（跳过上传）：${NCNN_LIB_DIR}"
    fi
fi

# 6.2 上传 NCNN 模型文件（推理启用时需要）
NCNN_MODEL_PARAM="${WORK_DIR}/../model_ncnn.param"
NCNN_MODEL_BIN="${WORK_DIR}/../model_ncnn.bin"
NCNN_MODEL_LABELS="${WORK_DIR}/../model_ncnn.labels.txt"
for f in "${NCNN_MODEL_PARAM}" "${NCNN_MODEL_BIN}" "${NCNN_MODEL_LABELS}"; do
    if [ -f "${f}" ]; then
        info_echo "检测到模型文件，开始上传: ${f}"
        upload_file_atomic "${f}" "${REMOTE_PATH}" "$(basename "${f}")" || error_exit "模型文件上传失败，请检查网络/远程权限！"
    else
        info_echo "未找到模型文件（跳过上传）：${f}"
    fi
done

# 7. 全部执行完成
info_echo "✅ 所有操作执行完成：清理目录 → cmake编译 → make编译 → 文件上传 均成功！"
exit 0
