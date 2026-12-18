# Open3D TSDF 实时扫描融合（C++）

消费级桌面物体扫描场景的**纯软件**重建方案：默认用高质量**合成马克杯环绕扫描**驱动实时 TSDF 融合 UI，扫描结束后做预处理构网并导出 mesh。**不做纹理映射。**

位姿可来自合成真值 / 自有数据集 / 外部位姿文件 / **可配置 SLAM + 全局 PoseGraph（BA 风格）精化**。

> 默认演示**不使用** TUM、Redwood、ICL-NUIM 等实验室 benchmark 数据集。

---

## 1. 目标与边界

### 做

| 能力 | 说明 |
|---|---|
| 合成扫描数据 | 桌面马克杯 / 球体簇，转台式轨道 + 深度噪声 |
| 实时融合 UI | Open3D Visualizer，边扫边长点云 |
| TSDF 融合 | `ScalableTSDFVolume` |
| 扫描后构网 | Marching Cubes → 清理 / 法线 / 简化 → PLY |
| 位姿可配置 | `synthetic` \| `dataset` \| `external` \| `slam` |
| SLAM / BA | Open3D RGB-D odometry + PoseGraph 全局优化（可关） |

### 不做

- 纹理 / UV 烘焙
- 相机 SDK、设备驱动
- 学术 lab 序列作为默认 demo
- 完整 ORB-SLAM3（预留 `pose_mode: slam` 后端可替换）

---

## 2. 架构

```text
┌──────────────────────────────┐
│ SyntheticScanner（默认数据）  │  或 Dataset / External poses
└──────────────┬───────────────┘
               ▼
┌──────────────────────────────┐
│ IPoseProvider                │
│  Fixed | Slam(+PoseGraph BA) │
└──────────────┬───────────────┘
               ▼
┌──────────────────────────────┐
│ TsdfFusion（实时 integrate）  │──► Visualizer 点云预览
└──────────────┬───────────────┘
               ▼ 扫描结束
     可选 GlobalRefine + re-integrate
               ▼
┌──────────────────────────────┐
│ MeshPostProcess（无纹理）     │──► out/recon.ply
└──────────────────────────────┘
```

### 阶段状态机

1. **Scanning** — 逐帧取位姿 → TSDF integrate → 刷新点云  
2. **PoseRefine**（可选）— PoseGraph 全局优化  
3. **Reintegrate**（可选）— 用精化位姿清空并重融  
4. **PostProcess** — 抽 mesh、清理、简化、导出  
5. **Done** — 窗口展示最终几何（法线着色）

---

## 3. 目录结构

```text
Open3D_TSDF_Recon/
  CMakeLists.txt
  README.md
  configs/
    desktop_object.json          # 默认：合成桌面场景 + GT 位姿
    desktop_object_slam.json     # 演示：SLAM + BA + 重融
  docs/
    architecture-meshing.md      # 融合/构网架构与关键代码（优先读）
    case-tsdf-meshing-fix.md  # 案例：桌面锯齿碎面 / Poisson 选型错误
  include/tsdf_recon/
  src/
  data/                          # 可选：导入自有 RGB-D；生成序列可写到 data/generated/
  out/                           # 重建输出
```

**构网默认**：`post.mesh_backend = "marching_cubes"`（TSDF Surface Nets）。

- 架构与代码索引：[docs/architecture-meshing.md](docs/architecture-meshing.md)  
- 排障案例：[docs/case-tsdf-meshing-fix.md](docs/case-tsdf-meshing-fix.md)

---

## 4. 数据约定

几何单位：**米**。深度图可用毫米 uint16，经 `depth_scale` 换算。

### 导入数据集（自有消费级捕获，非 lab benchmark）

```text
dataset/
  color/00000.jpg
  depth/00000.png
  intrinsics.json
  poses.txt              # 每帧 4x4，行优先，camera_to_world
  meta.json              # depth_scale, depth_trunc, pose_convention
```

把手机 LiDAR / RealSense / 结构光扫的桌面物体按此格式放入即可；`pose_mode: dataset`。

### 合成数据（默认）

程序内用 Open3D `RaycastingScene` 对马克杯网格射线求交生成 depth，轨道环绕模拟手持/转台扫描，并加轻微深度噪声。可设 `synthetic.save_sequence: true` 落盘，便于之后用 `dataset` 模式回放。

---

## 5. SLAM / BA 配置

```json
"pose_mode": "slam",
"slam": {
  "enabled": true,
  "backend": "open3d_rgbd_odometry",
  "global_ba": {
    "enabled": true,
    "trigger": "on_scan_end",
    "reintegrate_tsdf": true
  }
}
```

| 项 | 含义 |
|---|---|
| `pose_mode: slam` | 用 RGB-D 里程计在线估位姿 |
| `global_ba` | 扫描结束后 PoseGraph 全局优化（BA 风格位姿精化） |
| `reintegrate_tsdf` | 精化后建议重融，否则旧 TSDF 观测不会自动纠正 |

默认 `desktop_object.json` 关闭 SLAM/BA，使用合成真值位姿，保证开箱 demo 稳定。

---

## 6. 关键 TSDF 参数

| 参数 | 桌面小物体建议 |
|---|---|
| `voxel_length` | `0.003` |
| `sdf_trunc` | `≈ 4 × voxel_length` |
| `depth_trunc` | `1.0 ~ 1.5` |
| `integrate_color` | `false`（本方案无纹理） |

---

## 7. 构建与运行

本仓库默认使用 **w64devkit**（路径：`C:\Users\lee\Downloads\w64devkit`）。

因 Open3D 在 Windows 上官方仅支持 MSVC、且难以在 MinGW 下编译，**运行时栈改为**：

- Eigen 3.4（头文件）
- GLFW 3.4 + OpenGL（实时 UI）
- 自研稠密 TSDF + Surface Nets 构网  
接口与流程仍保留：合成扫描 → 实时融合 → 可选 SLAM/BA 配置 → 预处理构网（无纹理）。

### 依赖（已放 `third_party/`）

- w64devkit（gcc/g++、CMake、Ninja）
- `third_party/eigen-3.4.0`
- `third_party/glfw-3.4`
- `third_party/stb`

### 一键构建（w64devkit）

```powershell
.\scripts\build.ps1
.\build-mingw\tsdf_scan_app.exe .\configs\desktop_object.json
```

SLAM/BA 演示：

```powershell
.\build-mingw\tsdf_scan_app.exe .\configs\desktop_object_slam.json
```

若未找到配置文件，程序会回退到内置合成马克杯默认参数。

---

## 8. 与经典系统的关系

| 系统 | 本项目 |
|---|---|
| KinectFusion 融合段 | `TsdfFusion` |
| BundleFusion / 全局 BA | 可选 PoseGraph；默认关 |
| ORB-SLAM | 不做全栈；`IPoseProvider` 可后续替换后端 |

---

## 一句话

**开箱用消费级风格合成扫描看实时 TSDF 融合；位姿与 SLAM/BA 可配置；扫完构网导出，不做纹理。**
