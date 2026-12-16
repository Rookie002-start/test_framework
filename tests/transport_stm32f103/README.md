# STM32F103C8T6 阶段 2 实板验收

本测试固件使用项目的 CAN 和 UART 端点，每次复位后执行一轮，由 USART1 输出 Ztest 的通过或失败结果。

## 接线

| 用途 | 接线 |
| --- | --- |
| CMSIS-DAP 烧录 | SWDIO 接 PA13，SWCLK 接 PA14，GND 共地。烧录器若有 VTref 输入，将其接至板上 3.3 V。BOOT0 置低。 |
| 查看测试结果 | 3.3 V USB 转串口的 RX 接 PA9（USART1 TX），GND 共地，终端设置为 115200 8N1。只读日志时接这两根线即可。 |
| USART2 实物回环 | 用跳线短接 PA2（TX）和 PA3（RX），波特率为 115200。 |
| CAN1 芯片内部回环 | PB8 和 PB9 留空。bxCAN 在控制器内部把发出的帧送回接收路径。 [ST RM0008 §24.5.2](https://www.st.com/resource/en/reference_manual/cd00171190.pdf#page=659) |

## 构建与烧录

在 Zephyr 环境中，从项目根目录运行脚本，构建成功后会通过 CMSIS-DAP 烧录并校验。

```sh
bash tests/transport_stm32f103/build_and_flash.sh
```

只构建时加 `--build-only`。固件默认生成到 `build/transport_stm32f103/zephyr/`，可用 `ROBOT_TEST_BUILD_DIR` 指定其他构建目录。

```sh
bash tests/transport_stm32f103/build_and_flash.sh --build-only
```

## 判定结果

打开串口终端后复位板子，查看各项测试的 `PASS` 或 `FAIL` 以及最后的汇总。

| 测试 | 通过条件 |
| --- | --- |
| `can_internal_loopback` | 收回两帧标准报文，核对 ID、帧格式、长度和负载，确认两帧均已发送完成且未丢帧。 |
| `uart_pin_loopback` | 从 PA2 发出 128 个测试字节，经跳线从 PA3 收回，逐字节比对，并核对发送完成提交、接收错误和丢字节统计。 |
| `zz_service_stack_watermark` | 两项回环结束后读取 `transport_service` 线程的栈水位，记录本轮已用峰值、可用总量和剩余量，单位为字节。 |

移除 PA2 和 PA3 间的跳线后复位，可以确认 UART 项会报接收超时，同时 CAN 项可以独立完成。

## USART2 Async/DMA 回环

默认固件使用中断后端执行回环。DMA 版使用同一接线和 DMA1 的发送通道 7、接收通道 6 执行回环，并验证 DMA 发送中止后重启仍可正常收发。两种后端分别构建和验收。

```sh
west build -b stm32f103 -d /tmp/robot-transport-stm32-dma tests/transport_stm32f103 -- \
  -DEXTRA_CONF_FILE="$PWD/boards/st/stm32f103/uart_dma.conf" \
  -DEXTRA_DTC_OVERLAY_FILE="$PWD/boards/st/stm32f103/uart_dma.overlay"
west flash -d /tmp/robot-transport-stm32-dma -r openocd --verify
```

常规应用也可使用相同配置片段和 overlay 构建。使用带数据缓存的平台时，板级组装需为收发缓冲选择 DMA 可访问的非缓存内存。

## 外部 CAN bus-off 台架

外部总线测试使用同一套件的可选构建，需将 PB8/PB9 接到 CAN 收发器，并连接有正确终端和对端应答的独立 500 kbit/s 测试总线。夹具需要能在指定阶段制造发送位错误，并能恢复正常应答。

使用现有 Zephyr 工具链和模块设置，将构建目录切换到专用目录并配置 `-DROBOT_TEST_CAN_BUS_OFF=ON`。打开 USART1 日志后烧录。外部测试先确认对端能应答标准帧 `0x456#B0`，然后按串口提示操作。

| 串口提示 | 台架动作 |
| --- | --- |
| `BUS_OFF_INJECT` | 开启针对 `0x456` 探测帧的故障注入。固件最多等待 30 秒确认硬件 bus-off 并验证发送入口关闭。 |
| `BUS_OFF_RESTORE` | 关闭故障注入并恢复正常应答。固件在约 20 秒内等待自动恢复和夹具应答。 |
| `BUS_OFF_RX_CHECK` | 收到板端恢复探测帧 `0x456#B1` 后，从对端发送标准帧 `0x123#A5`。固件校验新会话的接收并输出 bus-off 和恢复次数。 |
