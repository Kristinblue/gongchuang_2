# 2026-12-02 getobj 30 组仿真测试报告

- **测试分支**：`exp/getobj`（基于阶段二优化提交 `32d22e3`）
- **仿真配置**：`run_sim.sh mode:=getobj`、`claw_20261125.onnx`（`conf_threshold=0.5`）、单组上限 `60s`（到达 `grab_closed` 即停止）。

## 一、整体指标

| 指标 | 数值 | 说明 |
| :--- | :---: | :--- |
| 总测试组数 | **30** | 覆盖正对/偏角/正交/背对 180°/远距 20°/近距/打散分布 |
| 完全通过（`grab_closed` 且物理抓稳） | **19 / 30 (63.3%)** | 一次直抓成功：**13** 组；打散一次后成功：**6** 组 |
| 状态机到达 `grab_closed` / 物理抓稳 `phys_ok` | **19 / 21** | 另有 2 组在 60s 截止时物理其实已夹住 |
| 通过组耗时（均值 / 中位 / 最快 / 最慢） | **27.05s / 21.30s / 12.62s / 57.72s** | 含搜寻、追踪、接近与 `retreat+verify` |
| 全部 30 组耗时（均值 / 中位） | **39.15s / 38.09s** | 超时组按 60s 上限计入 |
| `close` / `verify` / `scatter`（总计 / 场均） | **49 (1.63) / 48 (1.60) / 29 (0.97)** | 单组最多 `scatter=3` |

## 二、6 页图文总览（每页 5 组：左边俯视图 + 右边最后 3 帧合爪/复查画面）

- **怎么看标题栏**：绿色=抓稳通过，红色=60s 未收口；上面直接写了 **用时、合爪/复查/打散次数、抓到哪一块**。
- **怎么看左边俯视图**：紫点 `S` 是起点，绿/红点 `E` 是终点；蓝线=`search`、橙线=`track`、绿线=`grab`；黄圈=被夹住的那块物块。
- **怎么看右边 3 张图**：按时间展示最后阶段（如 `grab/verify` 低头复查 → `grab_closed` 夹稳定格），想看某一组从头到尾每一帧再点下面表格的动作长图。

### 第 1 页：T01 ~ T05
![第1页 T01~T05](sim30/summary_page_1.png)

### 第 2 页：T06 ~ T10
![第2页 T06~T10](sim30/summary_page_2.png)

### 第 3 页：T11 ~ T15
![第3页 T11~T15](sim30/summary_page_3.png)

### 第 4 页：T16 ~ T20
![第4页 T16~T20](sim30/summary_page_4.png)

### 第 5 页：T21 ~ T25
![第5页 T21~T25](sim30/summary_page_5.png)

### 第 6 页：T26 ~ T30
![第6页 T26~T30](sim30/summary_page_6.png)

## 三、未通过组原因归类（共 11 组）

- **T01** `T01(-0.65,0.00,0deg)`：终态 `grab`，`c=3 v=3 s=3`，`phys_ok=False (None)`；末段 `grab/verify:停车低头，只检查爪口范围 -> grab/scatter:合爪复查发现多块或错块，开爪向前推`
- **T02** `T02(-0.65,0.00,35deg)`：终态 `grab`，`c=3 v=2 s=2`，`phys_ok=True (block_green_01)`；末段 `grab/close:前进到位，合爪 -> grab/retreat:合爪后退开物块堆`
- **T04** `T04(-0.65,0.00,180deg)`：终态 `track`，`c=2 v=2 s=2`，`phys_ok=False (None)`；末段 `search/:准备搜寻 -> track/:发现可用画面，停车进入追踪`
- **T07** `T07(-0.50,-0.55,50deg)`：终态 `grab`，`c=2 v=2 s=2`，`phys_ok=False (None)`；末段 `grab/forward:开爪直接前进 14 cm -> grab/retreat_search:前进未收到到位回包，停车重新搜寻`
- **T10** `T10(0.00,0.75,-90deg)`：终态 `grab`，`c=3 v=3 s=3`，`phys_ok=False (None)`；末段 `grab/verify:停车低头，只检查爪口范围 -> grab/scatter:复查未确认抓到目标，准备打散重抓，开爪向前推`
- **T12** `T12(0.65,0.45,-145deg)`：终态 `grab`，`c=3 v=3 s=3`，`phys_ok=False (None)`；末段 `grab/verify:停车低头，只检查爪口范围 -> grab/scatter:合爪复查发现多块或错块，开爪向前推`
- **T16** `T16(-1.05,-0.35,18deg)`：终态 `search`，`c=0 v=0 s=0`，`phys_ok=False (None)`；末段 `search/:已用新画面确认爪口只有一个目标`
- **T18** `T18(-0.95,-0.65,35deg)`：终态 `grab`，`c=1 v=1 s=1`，`phys_ok=False (None)`；末段 `grab/verify:停车低头，只检查爪口范围 -> grab/scatter:合爪复查发现多块或错块，开爪向前推`
- **T19** `T19(0.85,0.65,-140deg)`：终态 `track`，`c=2 v=2 s=2`，`phys_ok=False (None)`；末段 `search/:准备搜寻 -> track/:发现可用画面，停车进入追踪`
- **T22** `T22(-0.45,-0.15,20deg)`：终态 `search`，`c=3 v=3 s=3`，`phys_ok=False (None)`；末段 `grab/scatter:复查未确认抓到目标，准备打散重抓，开爪向前推 -> search/:准备搜寻`
- **T25** `T25(-0.80,0.10,120deg)`：终态 `grab`，`c=2 v=2 s=2`，`phys_ok=True (block_green_06)`；末段 `track/:发现可用画面，停车进入追踪 -> grab/forward:开爪直接前进 14 cm`

## 四、30 组明细链接

| 编号 | 场景 | 结果 | 终态 | 物块 | 耗时(s) | c/v/s | 俯视图 | close 后全动作长图 |
| :---: | :--- | :---: | :--- | :--- | :---: | :---: | :--- | :--- |
| T01 | T01(-0.65,0.00,0deg) | FAIL | grab | - | 60.05 | 3/3/3 | [trial_01_topdown.png](sim30/trial_01_topdown.png) | [trial_01_actions_all.png](sim30/trial_01_actions_all.png) |
| T02 | T02(-0.65,0.00,35deg) | FAIL | grab | block_green_01 | 60.03 | 3/2/2 | [trial_02_topdown.png](sim30/trial_02_topdown.png) | [trial_02_actions_all.png](sim30/trial_02_actions_all.png) |
| T03 | T03(-0.65,0.00,-45deg) | PASS | grab_closed | block_black_04 | 57.72 | 2/2/1 | [trial_03_topdown.png](sim30/trial_03_topdown.png) | [trial_03_actions_all.png](sim30/trial_03_actions_all.png) |
| T04 | T04(-0.65,0.00,180deg) | FAIL | track | - | 60.00 | 2/2/2 | [trial_04_topdown.png](sim30/trial_04_topdown.png) | [trial_04_actions_all.png](sim30/trial_04_actions_all.png) |
| T05 | T05(-0.75,-0.45,30deg) | PASS | grab_closed | block_black_04 | 42.89 | 2/2/1 | [trial_05_topdown.png](sim30/trial_05_topdown.png) | [trial_05_actions_all.png](sim30/trial_05_actions_all.png) |
| T06 | T06(-0.75,0.45,-30deg) | PASS | grab_closed | block_orange_01 | 19.62 | 1/1/0 | [trial_06_topdown.png](sim30/trial_06_topdown.png) | [trial_06_actions_all.png](sim30/trial_06_actions_all.png) |
| T07 | T07(-0.50,-0.55,50deg) | FAIL | grab | - | 60.06 | 2/2/2 | [trial_07_topdown.png](sim30/trial_07_topdown.png) | [trial_07_actions_all.png](sim30/trial_07_actions_all.png) |
| T08 | T08(-0.50,0.55,-50deg) | PASS | grab_closed | block_orange_01 | 14.48 | 1/1/0 | [trial_08_topdown.png](sim30/trial_08_topdown.png) | [trial_08_actions_all.png](sim30/trial_08_actions_all.png) |
| T09 | T09(0.00,-0.75,90deg) | PASS | grab_closed | block_green_07 | 36.52 | 2/2/1 | [trial_09_topdown.png](sim30/trial_09_topdown.png) | [trial_09_actions_all.png](sim30/trial_09_actions_all.png) |
| T10 | T10(0.00,0.75,-90deg) | FAIL | grab | - | 60.06 | 3/3/3 | [trial_10_topdown.png](sim30/trial_10_topdown.png) | [trial_10_actions_all.png](sim30/trial_10_actions_all.png) |
| T11 | T11(0.65,0.00,180deg) | PASS | grab_closed | block_black_02 | 34.64 | 2/2/1 | [trial_11_topdown.png](sim30/trial_11_topdown.png) | [trial_11_actions_all.png](sim30/trial_11_actions_all.png) |
| T12 | T12(0.65,0.45,-145deg) | FAIL | grab | - | 60.03 | 3/3/3 | [trial_12_topdown.png](sim30/trial_12_topdown.png) | [trial_12_actions_all.png](sim30/trial_12_actions_all.png) |
| T13 | T13(0.65,-0.45,145deg) | PASS | grab_closed | block_orange_04 | 15.55 | 1/1/0 | [trial_13_topdown.png](sim30/trial_13_topdown.png) | [trial_13_actions_all.png](sim30/trial_13_actions_all.png) |
| T14 | T14(-1.05,0.00,0deg) | PASS | grab_closed | block_orange_01 | 41.91 | 2/2/1 | [trial_14_topdown.png](sim30/trial_14_topdown.png) | [trial_14_actions_all.png](sim30/trial_14_actions_all.png) |
| T15 | T15(-1.05,0.35,-18deg) | PASS | grab_closed | block_orange_01 | 35.75 | 1/1/0 | [trial_15_topdown.png](sim30/trial_15_topdown.png) | [trial_15_actions_all.png](sim30/trial_15_actions_all.png) |
| T16 | T16(-1.05,-0.35,18deg) | FAIL | search | - | 60.05 | 0/0/0 | [trial_16_topdown.png](sim30/trial_16_topdown.png) | [trial_16_actions_all.png](sim30/trial_16_actions_all.png) |
| T17 | T17(-0.95,0.65,-35deg) | PASS | grab_closed | block_orange_01 | 33.30 | 1/1/0 | [trial_17_topdown.png](sim30/trial_17_topdown.png) | [trial_17_actions_all.png](sim30/trial_17_actions_all.png) |
| T18 | T18(-0.95,-0.65,35deg) | FAIL | grab | - | 60.03 | 1/1/1 | [trial_18_topdown.png](sim30/trial_18_topdown.png) | [trial_18_actions_all.png](sim30/trial_18_actions_all.png) |
| T19 | T19(0.85,0.65,-140deg) | FAIL | track | - | 60.03 | 2/2/2 | [trial_19_topdown.png](sim30/trial_19_topdown.png) | [trial_19_actions_all.png](sim30/trial_19_actions_all.png) |
| T20 | T20(0.85,-0.65,140deg) | PASS | grab_closed | block_orange_04 | 20.55 | 1/1/0 | [trial_20_topdown.png](sim30/trial_20_topdown.png) | [trial_20_actions_all.png](sim30/trial_20_actions_all.png) |
| T21 | T21(-0.45,0.15,-20deg) | PASS | grab_closed | block_orange_01 | 13.20 | 1/1/0 | [trial_21_topdown.png](sim30/trial_21_topdown.png) | [trial_21_actions_all.png](sim30/trial_21_actions_all.png) |
| T22 | T22(-0.45,-0.15,20deg) | FAIL | search | - | 60.02 | 3/3/3 | [trial_22_topdown.png](sim30/trial_22_topdown.png) | [trial_22_actions_all.png](sim30/trial_22_actions_all.png) |
| T23 | T23(0.45,0.15,-160deg) | PASS | grab_closed | block_orange_02 | 12.62 | 1/1/0 | [trial_23_topdown.png](sim30/trial_23_topdown.png) | [trial_23_actions_all.png](sim30/trial_23_actions_all.png) |
| T24 | T24(0.45,-0.15,160deg) | PASS | grab_closed | block_orange_04 | 12.98 | 1/1/0 | [trial_24_topdown.png](sim30/trial_24_topdown.png) | [trial_24_actions_all.png](sim30/trial_24_actions_all.png) |
| T25 | T25(-0.80,0.10,120deg) | FAIL | grab | block_green_06 | 60.03 | 2/2/2 | [trial_25_topdown.png](sim30/trial_25_topdown.png) | [trial_25_actions_all.png](sim30/trial_25_actions_all.png) |
| T26 | T26(0.25,-0.80,110deg) | PASS | grab_closed | block_green_08 | 39.66 | 2/2/1 | [trial_26_topdown.png](sim30/trial_26_topdown.png) | [trial_26_actions_all.png](sim30/trial_26_actions_all.png) |
| T27 | T27(-0.25,0.80,-70deg) | PASS | grab_closed | block_orange_01 | 18.88 | 1/1/0 | [trial_27_topdown.png](sim30/trial_27_topdown.png) | [trial_27_actions_all.png](sim30/trial_27_actions_all.png) |
| T28 | T28(0.95,0.15,175deg) | PASS | grab_closed | block_orange_02 | 21.30 | 1/1/0 | [trial_28_topdown.png](sim30/trial_28_topdown.png) | [trial_28_actions_all.png](sim30/trial_28_actions_all.png) |
| T29 | T29(-0.70,-0.30,15deg) | PASS | grab_closed | block_green_01 | 19.00 | 1/1/0 | [trial_29_topdown.png](sim30/trial_29_topdown.png) | [trial_29_actions_all.png](sim30/trial_29_actions_all.png) |
| T30 | T30(0.65,0.35,-155deg) | PASS | grab_closed | block_green_04 | 23.41 | 1/1/0 | [trial_30_topdown.png](sim30/trial_30_topdown.png) | [trial_30_actions_all.png](sim30/trial_30_actions_all.png) |
