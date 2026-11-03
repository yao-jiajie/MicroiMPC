# C12A 本体：逐连杆误差预算球模型

MicroiMPC 是关节空间目标跟踪与局部避障库。本目录是示例 C12A 的独立离线近似资产，包含底座和六个运动连杆，不含挂载工具。

当前 **606 球**，完整实体覆盖的内凹数值上界为 **0 mm**；未作区间算术认证。

| 连杆 | 球数 | 最大外凸预算 / mm |
| --- | ---: | ---: |
| base_link | 67 | 10 |
| link1 | 67 | 10 |
| link2 | 144 | 10 |
| link3 | 152 | 8 |
| link4 | 30 | 10 |
| link5 | 126 | 4 |
| link6 | 20 | 10 |

覆盖复核访问 233,553 个空间盒，未决为零；另有 170,336 个保留探针。

球心由 ASD 候选网格生成，先限制半径外凸再最小化覆盖球数；其余连杆几何保留。有限预算未证明连续球心空间的全局最少球数。

- [主模型](model.json)、[CSV](spheres.csv)、[球 URDF](c12a_spheres.urdf)、[预览](preview.html)。
- [完整覆盖](validation.json)、[逐连杆误差](geometry_error.json)、[独立探针](holdout.json)、[数量选择](selection.json)。
- [算法与复现](../../../docs/c12a_sphere_model.md)。
- [自碰撞审计](self_collision_validation.json)：12 组启用配对、65 个插值构型及球对穷举对照。
- [复用几何核验](reused_geometry_validation.json)：其余 328 球的局部几何和来源保持一致。
- [终点环境审计](goal_geometry.json)、[当前 B 样条绑定](../../environment_fields/c12a_per_link_30mm/README.md)。
