# Galaxis PICO 4 Ultra → AgiBot G2 遥操

这是 Galaxis 的 PICO 4 Ultra 双臂遥操项目。它读取本机 PICO PC Service 的头显和双手柄数据，并通过 GDK 2.6.3 控制 AgiBot G2 的双臂末端与 `omnipicker` 夹爪。

```text
PICO 4 Ultra
    → PICO PC Service (127.0.0.1:60061)
    → Galaxis PICO 数据适配层
    → 相对 6DoF 映射、超时、死区与限速
    → GDK 末端位姿控制 / omnipicker
    → AgiBot G2
```

默认是 dry-run：不导入 GDK、不创建 `Robot`、不发送任何机器人命令。真机模式需要明确确认参数。

## 操作

- 左/右 Grip：分别使能左/右机械臂；松开即解除该侧手臂控制。
- 手臂首次使能时记录当前手柄和机器人末端位姿，之后只控制相对变化，不会跳至 PICO 的绝对坐标。
- 夹爪连续遥操状态：当前 GDK 接入将手臂位姿伺服与夹爪位置服务串行化，以避免两条控制链路抢占；扣 Trigger 时手臂会短暂停止刷新。因此它不是“手臂不停、夹爪同步”的最终方案，未获得 GDK 的统一伺服/轨迹接口契约前，不建议在任务操作中启用 `--enable-grippers`。
- `Ctrl+C`：停止刷新控制命令。异常时先松开 Grip，必要时使用实体急停。

初始配置保守限制为 `0.08 m/s`、`45°/s`，并忽略 6 mm / 2° 内的追踪微抖。确认稳定前不要提高这些值。

## 环境

所需 Python 环境为 Conda `g2`。PICO SDK binding 已安装；其内部模块名称由供应商固定，项目代码会自动加载它，无需手动使用该名称。

启动 PICO PC Service：

```bash
adb wait-for-device && adb reverse tcp:63901 tcp:63901
```

准备 GDK 真机环境：

```bash
cd /home/ljy/桌面/galaxis
conda activate g2
source app/gdk/scripts/env.sh /home/ljy/桌面/galaxis/app
export PYTHONPATH=/home/ljy/桌面/galaxis/Galaxis-pico-g2-teleop:$PYTHONPATH
export LD_LIBRARY_PATH=/home/ljy/桌面/galaxis/app/gdk/build_dep/cpp/x86_64/lib:/opt/apps/roboticsservice/SDK/x64:$LD_LIBRARY_PATH
cd Galaxis-pico-g2-teleop
```

## Dry-run

在 PICO 客户端中开启 Controller Tracking，然后运行：

```bash
python scripts/hardware/galaxis_g2_teleop.py --duration 10 --telemetry-hz 10
```

正常时 `fresh=True`，`ts=` 持续变化，且左右 `pos=` 与手柄移动一致。查看当前坐标配置而不连接 PICO 或机器人：

```bash
galaxis-pico-g2-teleop --mapping-report
```

配置文件是 [`config/g2_teleop.json`](config/g2_teleop.json)，当前轴关系为：

```text
G2 x = -PICO z
G2 y = -PICO x
G2 z =  PICO y
```

## 真机

确认周围净空、实体急停可触达、双臂在安全位姿后，先只测试手臂：

```bash
python scripts/hardware/galaxis_g2_teleop.py \
  --robot \
  --i-understand-real-robot-will-move
```

手臂平稳后，可进行仅用于接口验证的夹爪测试：

```bash
python scripts/hardware/galaxis_g2_teleop.py \
  --robot \
  --i-understand-real-robot-will-move \
  --enable-grippers
```

夹爪命令仅在启动张开或 Trigger 目标实际变化时发送，不会定时重复下发。每次 Trigger 变化会先等待 100 ms 让 60 ms 手臂命令过期，发送夹爪后再等待 250 ms 重新使能手臂；它只能防止两条 GDK 控制链路同时抢占，不能提供连续操作体验。若开闭方向反了，只交换配置中 `gripper.open_position` 与 `gripper.closed_position`，不要修改手臂坐标矩阵。

GDK 末端位姿控制没有碰撞检测。本项目的超时、速度限制、死区与 Grip 使能仅是附加保护，不能代替机器人自身限制、现场安全员和实体急停。

## 验证

```bash
conda activate g2
cd /home/ljy/桌面/galaxis/Galaxis-pico-g2-teleop
python -m unittest discover -s tests -v
python -m compileall -q galaxis_pico_g2_teleop tests scripts/hardware/galaxis_g2_teleop.py
```

## 目录

```text
Galaxis-pico-g2-teleop/
├── config/g2_teleop.json
├── galaxis_pico_g2_teleop/
├── scripts/hardware/galaxis_g2_teleop.py
├── tests/
├── plans/2026-07-14-galaxis-pico-g2-teleop.md
├── README.md
├── LICENSE
└── pyproject.toml
```
