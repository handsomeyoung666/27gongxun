# 同距择优增量回归

test_heading_planner.cjs和原生service_test.c覆盖两区同距选N8、障碍反置/空障碍选N5、无调向路径及较长路线不得因余量获胜。test_protocol.cjs扩展为16组场景并逐段比较完整道路序列。test_browser_native.cjs验证 E7 被封后 MCU 和离线均绕行 N3→N8→N6，以及NAV v3旧固件缺少NAVPOLICY时只禁用扩展。

测试接口、串口和BSP均使用替身，不访问硬件。浏览器测试截图可用NAV_TEST_SCREENSHOT指定，默认写临时目录。

# 时间窗与RX增量回归

build_native.ps1现在运行19组实际chassis_service.c测试及实际can_port.c的假HAL FIFO测试。tests/log_cases.json记录6份现场片段来源及回放假设。test_fault_log.cjs验证FAULT v2/v1及54列CSV；test_fault_browser.cjs验证配套页，可用NAV_TEST_SCREENSHOT指定测试截图，默认写系统临时目录。测试均不接真实硬件。

旧版“7类故障、50列CSV”的说明为历史记录；当前以本节及v2协议为准。

# 故障快照增量测试

`build_native.ps1`额外构建chassis_fault_test.exe，编译真实chassis_service.c和mecanum.c，用假BSP注入7类故障。`node tests/test_fault_log.cjs`验证字段、代次、int64和50列CSV；`node tests/test_fault_browser.cjs`通过实际C主机解析器验证自动5页读取、坏代次拒绝/恢复和断线导出，底盘状态为替身。测试用 `!fault` 不是MCU命令。

原生测试需要MinGW GCC；浏览器测试需要Playwright和Chrome，沿用NAV_TEST_RUNNER/NAV_PLAYWRIGHT/NAV_BROWSER环境变量。运行网页不需要开发依赖。测试不访问硬件。

# 05 / 06 增量回归

`build_native.ps1`现在同时构建aux_test.exe，覆盖使能确认、不持续读状态位、单次手动读取、反馈/速度超时和停止/失能失败重试。`node tests/test_aux_browser.cjs`验证实际页面→实际C协议/服务→假BSP，不访问物理设备。

测试进程辅助输入 `!auxpos`、`!auxflags`、`!auxcounts` 仅用于注入原始位置/状态和统计查询数，不是MCU串口命令。NAV v3及原底盘回归仍可执行。

# 开发回归（使用网页不需要这些工具）

离线算法：`node tests/test_planner.js`。

Windows原生测试使用MinGW GCC；在网页包目录执行：

```powershell
./tests/build_native.ps1 -FirmwareRoot 'C:/Users/Madmin/Desktop/27gongxun' -Gcc gcc
node tests/test_protocol.cjs
```

若GCC不在PATH，传入完整路径，并将其bin目录加入当前进程PATH。测试用CMSIS/底盘/UART替身不应加入正式固件构建；`!tick/!step/!mode/!motion`是测试进程的辅助输入，不是设备协议。

浏览器到实际C测试另需Node及Playwright开发依赖：

```powershell
node tests/test_browser_native.cjs
```

可以用环境变量NAV_PLAYWRIGHT指定Playwright模块路径，NAV_BROWSER指定Chrome/Edge可执行文件，NAV_TEST_RUNNER指定原生C测试程序。该脚本用127.0.0.1临时测试适配器替代Web Serial设备，实际执行固件的C协议/服务/算法；不打开COM口。它不能代替UART、FreeRTOS时序或实车联调。预览截图在未连接状态生成。


双起点回归：`node tests/test_start_frames.cjs`；另用Playwright执行 `node tests/test_browser_start.cjs`。后者模拟硬件状态，只验证网页坐标换算/帧字段/对齐管理，不代表实车动作。


本版NAV v2含负坐标整图变换及NAVPOINTS实际路径点。原底盘完整模拟回归可运行 `node tests/test_console_legacy.cjs`（Node 24；浏览器路径可由CHASSIS_TEST_BROWSER设置）。测试不会访问真实硬件。


本版新增首个中间节点调向回归：`node tests/test_heading_planner.cjs`。原生构建脚本会同时验证C航向规划。NAVINFO为v3，NAVBLOCK需stage/phase，NAVACTS只查询动作，不执行。浏览器测试使用本地适配器，不打开真实COM。
