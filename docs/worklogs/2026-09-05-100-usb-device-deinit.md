# USB Device 正常退出

- 目的：补齐 CH32 USBFS 的 dcd_deinit，避免 Stop/Restart 调用失败的 weak stub。
- 修改：关闭中断、USB port/DMA/上拉，复位 SIE，清空传输状态；主仓库加入实际函数寄存器模拟回归和修复清单。
- 验证：新增测试先因缺少实现失败；tests/run_tests.ps1 全部通过（42 项 Python）；AM01 DEBUG=1 cross-build 通过，Flash 32140 B。
- 限制：尚未烧录；待测 OUT2 切换及重复 Stop/Restart。pre-commit 未安装，未运行其检查；未执行跨 MCU 全 examples 构建，以实际 CH32L103 application 构建验证。
- 提交：Fix CH32 USBFS device deinitialization。

