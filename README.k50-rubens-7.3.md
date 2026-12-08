# K50 (rubens / MT6895) mainline 内核 —— 7.3 移植树

基线：上游 `MT6895-Mainline/linux` 的 `7.3-mt6895-xiaomi-xaga`（`c2cae7e902`），内核版本 7.3.6。
本树在基线上叠加 K50 设备层，并把整棵树的 `xaga` 命名清除。

## 分支

| 分支 | 内容 |
|---|---|
| `upstream/7.3-xaga` | 上游原样 |
| `baseline/port-parent` | 三方合并的 base（= v0 的父提交） |
| `port/k50-7.3-v1` | 移植成果：v0（设备层）+ v1（合并 + 去 xaga） |
| `master` | 与 `port/k50-7.3-v1` 同内容（带 upstream 补丁的 .renames.txt） |

## 构建

```sh
make ARCH=arm64 LLVM=-18 olddefconfig
make ARCH=arm64 LLVM=-18 -j6 Image.gz dtbs
```

工具链是 clang-18 + ld.lld-18（宿主没有裸 `clang`，用 `LLVM=-18`）。

配置要点：

- `CONFIG_KALLSYMS_ALL` 关闭 —— 压缩内核才塞得进 boot_a 现有的 kernel_size 槽位
  （19,968,647 B）。代价是 /proc/kallsyms 只剩函数符号。
- mt8183/8188/8192/8195/8365 的音频模块关闭 —— 7.3 树里它们的 AFE 枚举与
  mtk-base-afe.h 冲突，无法全量编译。K50 用 MT6895 + MT6368。

## 与上游的差异

净 314 文件，+55541 / −63195。

- **K50 设备层**（v0 新增）：L11a 触摸（`drivers/input/touchscreen/L11a_fts_spi/`）、
  panel-l11a、rubens 板级 dts、goodix_fp、CCCI 最小基带驱动、CAMSV 采集驱动。
- **去 xaga**（v1）：删除 xaga 板级 dts / xaga.config / xaga-camera.dtsi /
  xaga-marker-writer / xaga-platform-profile / xaga_cp_* 充电泵；
  `XAGA_CAM` → `RUBENS_CAM`；sensorhub 导出名 `xaga-*` → `rubens-*`；
  `xaga_fence_sanitize_name` → `rubens_fence_sanitize_name`。
- **平台层保持 7.3 原样**：mt6895.dtsi、mt6895-pinfunc.h、pinctrl/clk/iommu/pm-domain
  等在 7.2 与 7.3 上逐字节相同，无需搬运。

## 合并策略

rubens 分支叠在 7.3-rc1 时代的主线上，它的共享平台文件比 7.3-xaga **旧**。
合并时 theirs 必须取 rubens 分支头，而不是手机上那份工作树 —— 否则
mediatek_v2 会掉 946 行，mtk_drm_crtc.c 的 stale-event 空指针修补会被回退。

## 状态

2026-12-06 首刷失败：boot.img 写入并回读校验一致，但重启后设备彻底离线，
新内核在 console 起来之前就死。已用 fastboot 刷回原内核。
排查需要串口日志，或按子系统逐步补回 K50 的平台自修补。

详见 `/mnt/d-data/K50-Debian/docs/KERNEL_73_PORT_STATUS.md`。
