# 离线日志分析

`plot.py` 和 `fast_lio_time_log_analysis.m` 是保留的离线分析工具，不是运行时
日志输出目录。ROS 2 节点把日志写到 `<output-root>/Log/`；从该目录运行工具
或把对应文件复制到工具的工作目录。

- `plot.py` 读取 `mat_pre.txt` 和 `mat_out.txt`。
- `fast_lio_time_log_analysis.m` 读取 `fast_lio_time_log.csv`。

只有启用 `runtime_pos_log_enable` 时才会生成 `mat_out.txt` 和 timing CSV；
`mat_pre.txt` 始终随保留结果写入。工具不会读取已退役的 ROS 1 头文件或
仓库内固定输出路径。
