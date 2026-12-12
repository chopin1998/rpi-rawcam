# rpi-rawcam

rpi-rawcam 是一套支持桌面客户端（C/S）和 Web 浏览器免客户端访问（B/S）的 MIPI RAW 相机采集软件。服务端 `rawcamd` 跑在单板机上，负责采集图像、硬件编码预览和控制相机；既可以通过 Linux 桌面端或命令行连接控制，也可以通过板上的轻量 Web 网关直接用浏览器看实时压缩流、调曝光与增益，并抓拍保存 10/12-bit 无损原图。

## 亮点

1. **三块板共用一个客户端。** 树莓派 5 的 TC-IMX585 使用 RP1-CFE 采集全幅黑白 RAW12。 树莓派 4B 用 Broadcom VPU 硬编 H.264，ROCK Pi 4C 用 Hantro VPU 硬编 MJPEG。客户端连接后自动识别板子和相机，操作方式一样。
2. **看预览时也能抓完整的 RAW10/12。** 点一下 **Snap 12-bit Lossless**，就能从相机取一张无损原图。两块板均用单色 VEYE `RAW-MIPI-IMX462M` 实测，全幅抓拍是 1944 × 1096，树莓派的 H.264 预览为 1920 × 1088。
3. **桌面端也用硬件加速。** H.264 优先走 VA-API 硬解，驱动不支持时切到软件解码。OpenGL 着色器在 GPU 上解包 RAW10/12，做黑白电平调整、Gamma、伪彩和缩放。

## 部署和使用

### 树莓派 5 + TC-IMX585 黑白模组

使用厂家的转接线连接 **CAM/DISP1**。Pi 5 使用系统的 `rp1-cfe` 接收数据，推荐将独立的 `imx585m_kernel_driver` 仓库放在本项目旁边，部署脚本会编译其中的 `imx585m` 模块。可通过 `IMX585_DRIVER_DIR` 指定其他位置。只有找不到独立仓库时才回退到内置的全幅 SDR12 驱动。独立驱动使用 `rawcam,imx585m` 设备树标识，系统原模块保留。无需 libcamera 或 VEYE 子模块。已在内核 `6.18.65+rpt-rpi-2712` 实测。准备脚本为这款模组从 GPIO48 输出约 24 MHz XCLK，占用 RP1 PWM1 通道 0；若 PWM1 已由风扇等设备占用，脚本会报错退出。

在 Pi 上，从本项目根目录运行以下命令即可手动启动：

```bash
./deploy.sh --imx585 --no-service
./server/start.sh
```

部署会为运行中的内核编译模块，内核升级后请重新运行。若之前使用本项目早期的临时 `sony,imx585-aamr` overlay，可先正常重启清除旧配置，再运行部署命令。

如需开机自动启动，改用 `./deploy.sh --imx585`。它安装系统服务 `rawcam-imx585.service` 来准备 CAM1 时钟及设备树，并安装原有的 `rawcam.service` 用户服务负责采集。默认端口仍是 5600、5601、5602。若要关闭自启动，运行 `systemctl --user disable --now rawcam.service` 和 `sudo systemctl disable rawcam-imx585.service`，重启后本项目的临时设备树不再加载。此配置不会修改 `config.txt`。实测 6.18.65 内核在运行时卸载 RP1 PWM overlay 会在 `rp1_pwm_remove` 中 Oops，请通过正常重启释放时钟设备。

电脑上的原有客户端可以直接使用：

```bash
cd viewer
uv run rawcam -H rpi5tim.local status
uv run rawcam -H rpi5tim.local sensor                  # 读取底层控件、范围、步长和可写状态
uv run rawcam -H rpi5tim.local sensor exposure_lines 1000
uv run rawcam -H rpi5tim.local sensor black_level 50   # 黑电平恢复默认 200 DN
uv run rawcam -H rpi5tim.local sensor gain_code 20     # 0.3 dB/码，20 为 6 dB
uv run rawcam -H rpi5tim.local set -e 20ms -g 6 --fps 10
uv run rawcam -H rpi5tim.local snap -o frame.png
uv run rawcam -H rpi5tim.local snap -e 750ms -g 3 -o long.tiff
uv run rawcam -H rpi5tim.local set --mode lossless
uv run rawcam -H rpi5tim.local stream --rawc -n 10 > frames.rawc
```

- 默认采用 3856 × 2180 单通道 RAW12，抓拍与无损流保留行填充，实测步长 5792 字节。16 位 PNG/TIFF 保留原始 DN 值。默认桌面预览为 `preview8`，可切换 `lossless`。协议发送最新帧，网络带宽不足时会跳号。可从状态读取当前采集帧率，检查 RAWC 帧头的 frame_seq 可判断网络侧是否收齐。
- 曝光、增益与帧率通过 V4L2 控件设置。服务启动时用 CFE 帧时间戳测量行周期，然后把传感器的行数换算为微秒。长曝光时自动延长帧周期，专用单拍拍完后恢复直播参数。帧头的曝光和增益来自驱动控件读回。
- 桌面端在 **Gain (Manual) → IMX585 sensor controls…** 中操作。网页有同名折叠面板，CLI 使用 `rawcam sensor`。三个入口都从服务读取实际量程、步长和当前值。
- `gain_code` 是传感器的总增益，范围 0–240，步长 0.3 dB；普通 Gain 控件单位为 dB。IMX585 使用 `0x306c`，6.18.65 系统驱动使用的 `0x3070` 会导致控制值变化却不改变此模组的 RAW 亮度。传感器类型从 IMX585 的 `0x5a18` 读取。
- `hcg` 在 LCG（0）与 HCG（1）之间切换。启用前请先将 Gain 调到至少 10.2 dB（码 34），切回 LCG 后可用 0 dB。`black_level` 范围 0–1023，RAW12 下 1 码为 4 DN，默认码 50。改变它会改变原始测量基线。
- `exposure_lines`、`vblank` 单位为行，`hblank` 单位为像素时钟数。增大行长时维持行数，同时更新曝光和帧周期的换算。缩短帧长可能限制曝光。可读出 `line_us`、`pixel_rate_hz`、`link_frequency_hz`、安装旋转与朝向。
- `hflip`、`vflip` 控制镜像。`test_pattern` 提供关闭和 12 个测试图，菜单名随 API 返回。全白用 2，恢复实拍用 0。
- 独立驱动增加全幅 RAW10/12、硬件 ROI、1920×1080 合并读出和两种实验性 ClearHDR。用 `rawcam sensor readout_mode` 查看菜单。模式 0 是线性 SDR12，模式 4 才打开灰度压缩。测荧光时建议使用模式 0、固定曝光／增益／黑电平，并保存无损帧。
- RAW16 的 RP1 原始字节为高字节在前，RAWC 像素格式为 `Y16_BE`。Viewer 和 Web 的 PNG/TIFF 转换按此顺序解析，原始二进制保持相机的数据。RAWC 帧标志位 4、5、6 分别代表 ClearHDR、CCMP 和合并。CCMP 的 DN 是压缩码值，不能和线性 RAW12 直接比较。
- 线性 SDR 的 ROI 支持最小 1024×956，横纵偏移以 2、4 为步长，宽高以 16、4 为步长。读出切换会重启采集并重测行周期。HCG 和 HDR 互斥。模组没有可用的唯一序列号，按序列号归档的暗场和坏点表保持关闭。
- 运行 `PYTHONPATH=viewer viewer/.venv/bin/python server/tests/pi5_imx585_modes.py rpi5tim.local` 可验证读出切换、模式标记、黑白图案和 RAW10 裁剪。测试前请使用线性全幅 RAW12 并保持光照稳定。
- 板端集成测试命令为 `PYTHONPATH=viewer viewer/.venv/bin/python server/tests/pi5_imx585.py rpi5tim.local`，请在相机空闲时从电脑运行。它会测试控制与数据端口、单拍及恢复路径，最后还原直播参数。加 `--photometric` 可在恒定照明、0 dB 时适度欠曝的场景验证 0/12/24 dB 的真实 RAW 响应与黑电平偏移。该项在全黑或饱和时无效。

**恢复采集。** Pi 在线、rawcamd 运行时，桌面的 Reset Camera 可以重新连接控制端口、停止采集、重新打开 RP1 视频节点，让新版驱动检查芯片 ID，并在电路提供复位线时切换 XCLR。内核在下次开流时重写传感器配置和缓存的控件。服务端收到新帧后才报告恢复成功。如果仅预览 socket 断开，控制连接保持可用，复位后 Viewer 重新连视频端口。旧版驱动通过原有的采集重启流程兼容。

如果整板掉电、系统死机或者 rawcamd 未启动，Viewer 无法向它发送复位命令。Pi 和采集服务恢复后可以直接点 Reset Camera。使用临时部署的 Pi 在重启后需要重新运行本节的部署和启动命令。处理排线应先断电。实板测试可用 `PYTHONPATH=viewer viewer/.venv/bin/python server/tests/pi5_reset_viewer.py rpi5tim.local`，测试期间请保持其他客户端的采集参数不变。

### 树莓派 4 和 RK3399 的 IMX462 部署

ROCK Pi 4C 的相机排线接 Micro-HDMI 和耳机口旁边的 **J8203**。接好后用板上的普通账号运行：

```bash
git clone --recurse-submodules https://github.com/chopin1998/rpi-rawcam.git ~/rpi-rawcam
cd ~/rpi-rawcam
./deploy.sh
```

脚本会安装驱动、配置开机设备树、编译 `rawcamd` 并启用 systemd 用户服务。安装时会用到 `sudo`，配置好后开机无需登录。如果脚本刚添加了 `video` 或 `i2c` 组权限，重启后生效。

<details>
<summary>更新服务、查日志和回退</summary>

- 驱动和开机配置已装好时，用 `./deploy.sh --service-only` 更新服务。只想手动运行，可以用 `./deploy.sh --no-service` 安装。
- 用 `systemctl --user status rawcam` 查看状态，`systemctl --user restart rawcam` 重启服务，`journalctl --user-unit=rawcam.service -f` 跟踪日志。
- 前台调试时，先用 `systemctl --user stop rawcam` 停掉后台服务，再运行 `./server/start.sh`。
- 回退时，先执行 `systemctl --user disable --now rawcam`，再运行 `sudo ./drivers/rpi/rollback.sh`（树莓派）或 `sudo ./drivers/rk3399/rollback.sh`（ROCK Pi），最后重启。 [RK3399 驱动文档](drivers/rk3399/README.md)

</details>

### 2. 在电脑上启动客户端

在 Linux 电脑上也拉取本仓库，进入 `viewer` 目录，用 `uv` 安装依赖并启动：

```bash
uv sync
uv run rawcam-viewer
```

### 3. 连接相机并采集

输入板子的主机名或 IP，点 **Connect**。看着预览调焦，按住 **Shift** 点击画面可按选中的区域自动调曝光和增益。

客户端会记住上次的地址、端口和显示设置。重新连接同一台相机时，会恢复上次已应用的曝光、增益、帧率、ROI、位深和预览模式。

预览卡住时，服务端会尝试通过 I²C 重启相机模组，并恢复原来的采集参数。Viewer 会显示恢复进度。恢复失败后，检查排线和相机供电，再点 **Reset Camera** 试一次。

点 **Snap 12-bit Lossless** 可保存为 16 位 PNG、TIFF 或 `.raw`。曝光超过 500 ms 时用 **Single Shot (12-bit)**（最大曝光、最小帧率和最大增益均由服务端自动探测上报，如 IMX462M 实测最长约 7.7 秒）。拍完可保存当前画面，或者点 **Resume Live** 回到预览。

默认 TCP 端口是 `5600`（控制）、`5601`（预览和无损流）、`5602`（抓拍和长曝光单拍）。

## 命令行

在 `viewer` 目录运行 `uv run rawcam --help`。只装命令行客户端时，用 `uv sync --no-default-groups`，然后直接运行 `.venv/bin/rawcam`，或激活虚拟环境后执行下面的命令。

```bash
rawcam -H marco-rpi4b.local status -j
rawcam -H marco-rpi4b.local set -e 12.5ms -g 6 --fps 30 --bit-depth 12 --roi 1280x720+0+0
rawcam -H marco-rpi4b.local snap -o frame.tiff
rawcam -H marco-rpi4b.local snap -e 2s -o long.png
rawcam -H marco-rpi4b.local snap -o - > frame.raw
rawcam -H marco-rpi4b.local stream -n 300 > preview.h264
rawcam -H rockpi-4c.local stream | ffplay -f mjpeg -i pipe:0
```

`set` 修改板上当前设置。抓拍使用当前 ROI 和位深，`snap -o -` 输出包含行填充的原始字节。`stream` 输出当前 H.264 或 MJPEG 码流，可用 `status` 查看预览模式。

## Web 访问（无客户端）

在板上（或任意可访问板子的机器上）进入 `web` 目录启动轻量 HTTP/WebSocket 网关：

```bash
cd ~/rpi-rawcam/web
uv sync
uv run rawcam-web --port 8080            # 跑在板上默认连 127.0.0.1
# uv run rawcam-web --cam-host 192.168.110.40 --port 8080  # 也可远程代理
```

然后用任意浏览器访问 `http://<soc-ip>:8080`，即可查看实时压缩流（Web 端预览仅使用 MJPEG 直通 / H.264 fMP4 MSE 硬解，不推 RAW 预览流）、调节曝光/增益/帧率/ROI，并指定曝光与增益单帧抓拍下载 16-bit PNG / TIFF / `.raw` 无损原图。脚本也可以直接用 HTTP 接口抓拍：

```bash
curl -o shot.png "http://192.168.110.40:8080/api/raw?exposure_us=1500000&gain_db=3&format=png"
```

## 暗场采集和坏点校正

选用全幅 ROI 和所需位深（推荐 RAW12）。盖严镜头或传感器，保持遮光直到采集完成。暗场原始帧和 `BPX4` 两参数物理坏点表默认**直接保存在 SoC 端侧**（`server/dark/<十六进制序列号>/`），桌面端和 Web 端连接后在**后台自动加载**，前台可随时暂停/恢复校正或在后台重新读取。

```bash
# 直接在 SoC 端侧归档暗场并上传 v3 物理暗电流坏点表（无需本地目录）
rawcam -H rockpi-4c.local dark --confirm-dark
# 可选：额外保存本地副本，或从已有暗场目录离线重建并上传到 SoC
rawcam -H rockpi-4c.local dark --confirm-dark -e 250ms,2.5s -g 0,12,24 -n 5 -o dark-custom
rawcam -H rockpi-4c.local dark-rebuild viewer/dark_raw/dark_xxx --upload
# 抓拍时直接拉取 SoC 端侧坏点表校正
rawcam -H rockpi-4c.local snap --bad-pixels server -o corrected.tiff
```

- **检测与两参数物理建模（`BPX4`）**：每组曝光/增益先合成时间中值 Master Dark（滤除宇宙射线与瞬态尖峰并校验遮光有效性），经 3×3（8 邻域）空间中值扣背景并按每组实测底噪自适应检出；跨组用闭式非负加权最小二乘拟合每个缺陷像素的 `(offset_dn + rate_dn_per_s * t) * G`（同时覆盖光电二极管暗电流与读出管固定偏置两类缺陷）与传感器噪声模型 `base_noise + gain_slope * G`。任意曝光时间与模拟增益均按预测超额亮度 + 实测正向尖峰动态决定是否修复。
- **修复与显示**：采用 8 邻域梯度自适应插值（平坦区平滑降噪、强边缘自动沿最小梯度方向保边、严格限制在邻域 `[min, max]` 内不产生过冲）。桌面端支持独立开启“只标记不消除”模式，坏点标记采用纯 OpenGL 绘制（放大时空心方框不遮挡像素中心，悬停按屏幕半径拾取显示 `orig → fitted DN · b + r/s`），滚轮缩放锚定光标像素并在底部状态栏实时显示 `XY` 与 `DN`。
- **客户端 / Web 端**：桌面端通过 **Bad Pixels → Apply correction** 前台开关/暂停、**Reload from server (background)** 后台重载、**Mark hot pixels** 开关标记；Web 端通过侧栏 **Bad-Pixel Correction (SoC)** 卡片提供 Pause/Resume 开关和 Reload 后台重载按钮（接口 `/api/bad-pixels`、`/api/bad-pixels/toggle`、`/api/bad-pixels/reload`）。
- **SoC 端侧部署**：在板上运行 `make -C server` 重新编译，再用 `./deploy.sh --service-only` 更新服务。服务端在 `server/dark/<序列号>/`（可通过 `RAWCAM_DARK_DIR` 覆盖）保存 `.rawc` 暗场归档及 `bad-pixels-raw10-v4.bpx` / `bad-pixels-raw12-v4.bpx`（`BPX4` 魔数 + 12 字节头 `<Iff` + `count` 条 `<HHff` 记录）。
