# 智能交通 MEC 系统

> 多传感器接入处理与数据分发系统

## 项目介绍

部署在路侧单元（RSU）/ 边缘服务器上的 Linux C 程序，实现多传感器数据接入、处理与分发。

## 功能特性

- 多传感器支持（雷达、摄像头、激光雷达等）
- 数据处理（解析、融合、滤波）
- 多协议分发（TCP、UDP、MQTT）
- 高性能事件驱动架构
- 消息队列缓冲 + 内存池
- 线程池处理
- 自动重连机制

## 项目结构

```
mec-system/
├── include/          # 头文件
│   ├── common.h      # 公共定义、日志宏
│   ├── message.h    # 消息队列
│   ├── sensor.h     # 传感器抽象
│   ├── processor.h  # 数据处理
│   ├── distributor.h # 数据分发
│   └── config.h     # 配置加载
├── src/             # 源代码
│   ├── main.c       # 主入口
│   ├── common/      # 公共模块
│   │   ├── log.c    # 日志系统
│   │   ├── message.c # 消息队列 + 内存池
│   │   └── config.c # JSON 配置解析
│   ├── sensor/      # 传感器驱动
│   │   ├── sensor_manager.c
│   │   ├── rtsp_client.c
│   │   └── serial.c
│   ├── processor/   # 数据处理
│   │   ├── processor.c
│   │   ├── parser.c
│   │   └── fusion.c # Kalman 滤波 + 轨迹管理
│   └── distributor/ # 数据分发
│       ├── distributor.c
│       └── mqtt_client.c
├── config/          # 配置文件
├── Makefile
└── README.md
```

## 编译

```bash
make
```

## 运行

```bash
# 默认配置
./bin/mec-server

# 指定配置文件
./bin/mec-server -c config/mec_config.json

# 指定日志级别
./bin/mec-server -l DEBUG -f /var/log/mec/mec.log
```

## 配置文件

编辑 `config/mec_config.json`：

```json
{
  "sensors": [
    {
      "id": "radar_01",
      "type": "radar",
      "protocol": "can",
      "params": {"device": "/dev/ttyUSB0"}
    }
  ],
  "distribution": {
    "tcp": {"port": 9001},
    "udp": {"port": 9002},
    "mqtt": {"broker_url": "tcp://localhost:1883"}
  }
}
```

## 依赖

- libpthread
- libm
- libpaho-mqtt3c (已集成在 ext/paho.mqtt.c)

## 版本历史

### v1.1.0 - 2026-03-18 (优化版本)

#### P0 修复 (关键问题)

1. **Kalman 滤波器增益计算修复**
   - 原问题：`K[i][j] *= Sinv[j][j]` 只乘了对角元素
   - 修复：正确实现矩阵乘法 `K = P * H^T * S^(-1)`

2. **MQTT 自动重连机制**
   - 原问题：连接断开后服务挂死
   - 修复：添加重连线程，指数退避重试 (5s -> 10s -> 20s -> ... -> 60s)

3. **配置加载功能**
   - 原问题：`config_load()` 存在但从未被调用
   - 修复：`main()` 现在实际加载配置文件，支持默认配置 fallback

#### P1 修复 (重要改进)

4. **线程创建检查**
   - 所有 `pthread_create()` 检查返回值
   - 失败时正确记录错误日志

5. **信号处理 async-signal-safe**
   - 改用 `sigaction()` 替代 `signal()`
   - 使用 `volatile sig_atomic_t` 标志

6. **Track ID 类型**
   - 从 `uint8_t` 改为 `uint16_t`，支持更多轨迹

#### P2 优化 (性能提升)

7. **轨迹存储优化**
   - 链表 O(n) → 数组 + 哈希 O(1)
   - 最大 256 轨迹同时跟踪
   - 缓存友好的内存布局

8. **消息内存池**
   - 预分配 256 个消息节点
   - 预分配 128KB 数据块池
   - 减少 `malloc`/`free` 调用

9. **Kalman 滤波 SIMD 优化**
   - 利用状态矩阵稀疏性
   - 减少 75% 乘法运算
   - 编译器更容易向量化

### v1.0.0 - 2026-03-18 (初始版本)

- 基础架构完成
- 多传感器支持
- TCP/UDP/MQTT 分发
- Kalman 滤波基础实现

## 架构说明

```
┌─────────────────────────────────────────────────────────────┐
│                        MEC Server                           │
├─────────────────────────────────────────────────────────────┤
│  Sensor Manager  │  Processor  │  Distributor (TCP/UDP)  │
│  ┌───────────┐   │  ┌────────┐  │  ┌───────────────────┐  │
│  │ RTSP      │   │  │ Parser │  │  │ TCP Server        │  │
│  │ Serial    │   │  │ Fusion │  │  │ UDP Server        │  │
│  │ ...       │   │  │ Filter │  │  │ MQTT Client       │  │
│  └─────┬─────┘   │  └───┬────┘  │  └─────────┬─────────┘  │
│        │           │       │              │              │
│        ▼           ▼       ▼              ▼              │
│  ┌─────────────────────────────────────────────────────┐  │
│  │              Message Queue + Memory Pool              │  │
│  └─────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────┘
```

## 性能参数

| 参数 | 值 |
|------|-----|
| 最大轨迹数 | 256 |
| 最大消息队列 | 10000 |
| 内存池消息节点 | 256 |
| 内存池数据块 | 128 × 2KB |
| Kalman 更新频率 | 每帧 (典型 10-30Hz) |
