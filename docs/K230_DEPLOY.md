# K230 SD 卡文件放置说明

## 第一个 K230：红光 K230

用途：服务红色激光笔主控，完成基础部分视觉识别。它负责识别红光点、矩形框/黑框，并把坐标发给红光 STM32。

把下面目录中的所有文件复制到第一个 K230 的 `/sdcard`：

```text
k230/k230_1_red_target/sdcard/
```

复制后，第一个 K230 的 SD 卡应为：

```text
/sdcard/
├── main.py
├── change_threshold.py
├── find_color.py
├── get_rect.py
├── get_rect_ui.py
├── thresholds.json
└── libs/
    └── otherKey.py
```

说明：

- `main.py` 是红光 K230 的启动入口。
- `thresholds.json` 是 LAB 阈值文件，可通过屏幕调参界面更新。
- `libs/otherKey.py` 是额外外接按键定义，必须保持在 `/sdcard/libs/otherKey.py`。
- 若设备提示缺少 `libs.YbProtocol`，把亚博智能/CanMV 示例库里的 `YbProtocol.py` 放到 `/sdcard/libs/YbProtocol.py`。

## 第二个 K230：绿光 K230

用途：服务绿色激光笔主控，完成发挥部分视觉识别。它负责同时识别红光、绿光和矩形框，并把坐标发给绿光 STM32。

把下面目录中的所有文件复制到第二个 K230 的 `/sdcard`：

```text
k230/k230_2_green_tracker/sdcard/
```

复制后，第二个 K230 的 SD 卡应为：

```text
/sdcard/
├── main.py
└── get_light3.py
```

说明：

- `main.py` 和 `get_light3.py` 内容相同。
- 若希望上电自动运行，用 `main.py`。
- 若只想在 CanMV IDE 中手动运行，也可以直接运行 `get_light3.py`。

## 不要混放

- 第一个 K230 不要放绿光 `get_light3.py`。
- 第二个 K230 不需要红光的 `change_threshold.py/get_rect_ui.py` 这些菜单文件。
- 两个 K230 的串口都使用 `115200` 波特率。

