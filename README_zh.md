# 仿真公开代码副本

本仓库提供独立的仿真代码副本。
保留三种控制器和正文采用的三组采样间隔，不包含历史调参版本、原始大体积数据或视频。

## 使用方法

在 MATLAB 中把当前目录设为本文件所在目录，然后运行：

```matlab
experiment = open_experiment("proposed");  % 只打开，不启动仿真
```

需要开始仿真时，由使用者执行：

```matlab
out = sim('model', 'ReturnWorkspaceOutputs', 'on');
save_public_result(out, experiment.name);
```

第一行运行 0–50 s；第二行保存这一次明确传入的结果，并检查时间范围和日志。
不要改用旧工作区的 `xout`。必须先保存本组结果，再切换下一组。
模型有未保存编辑时，先保存或关闭再切换。

| 输入名称 | 对应内容 |
|---|---|
| `proposed` | 本文方法，采样 0.012 s |
| `qian_nominal` | Qian 名义方法，采样 0.012 s |
| `qian_ftc` | Qian FTC，采样 0.012 s |
| `sampling_0p001` | 本文方法，采样 0.001 s |
| `sampling_0p006` | 本文方法，采样 0.006 s |
| `sampling_0p016` | 本文方法，采样 0.016 s |

例如切换到 FTC：`experiment = open_experiment("qian_ftc");`，然后执行运行和保存两行。
每组仍有单独的 `model.slx` 以及四份控制器、规划器和系统文件。
没有集中重写控制律，没有修改参数、故障、拓扑或初值。

**不要递归添加所有目录到 MATLAB 路径。** 各组函数同名，入口函数负责选择正确目录。
保存文件统一位于 `data/<输入名称>/recorded_data.mat`；同组已有结果时会拒绝覆盖，
如需另存新运行，先自行移走该组旧结果目录。

## 绘图与视频

完成三个控制器实验并保存后，运行：

```matlab
result = run_paper_figures;
run_trajectory_videos
```

如果重新打开 MATLAB，先切到仓库根目录并执行 `addpath('plotting')`。
PDF 输出到 `plotting/output/`；三组 MP4 输出到其 `trajectory_videos/` 子目录。
视频包含轨迹、左右轮输入和全局包容目标误差。
绘图、视频导出只读已有数据，不启动仿真。

完成三组采样实验后，执行 `summary = summarize_sampling;`。
它按正文的 0–5 s 窗口生成采样补充分析表，不额外生成图。

## 本副本的范围

- 源实验和整理核验使用 MATLAB/Simulink R2026a；其他版本尚未核验。
- `.gitignore` 排除新生成的数据、图、视频及缓存，避免误上传。
- `data/reference_metrics/` 保留原正式结果的指标表，可用于复核。
- `docs/source_manifest.json` 记录复制来源和文件校验值。
- 详细配置与参考文献见 `docs/IMPLEMENTATION.md`。
- 本仓库尚未指定开源许可证。
