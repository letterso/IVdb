

# VDB数据结构

VDB的核心是一个**分层的动态数据结构**，它基于B+树和Octree（八叉树）等概念的扩展，被称为 VDB (Volume Data Block)，最开始由梦工厂动画公司 (DreamWorks Animation, DWA)开发，当前由Academy Software Foundation维护[openvdb](https://github.com/AcademySoftwareFoundation/openvdb)。具有以下特点：

- **层次结构:** 它由一个**根节点**（root_grid）、多个**内部节点**（inner_grid）和**叶节点**（leaf_grid）组成。这种层次结构允许它只存储和操作那些包含实际体积数据的区域（非空体素，Voxel），而跳过大量的空闲空间。

- **高效性:** 这种结构提供了以下优点：
  - **紧凑存储:** 大大减少了存储体积所需的内存，因为它不存储空闲空间。
  
  - **快速访问:** 提供了对高分辨率稀疏体积数据的快速随机访问。
  
  - **动态拓扑:** 能够有效地处理体积数据随时间变化（例如火焰和烟雾的流动、形状变化）所需的动态变化。
  
- **几乎无限的索引空间:** 它能够支持对高分辨率稀疏体积数据的处理，模拟出一个几乎无限的三维索引空间。

VDB分为三层从上到下为root-inner-leaf，具体如下：

![VDB数据结构](./.assets/VDB/VDB数据结构.png)

## Bonxai

openvdb对于机器人领域较为复杂，这里采用[Bonxai](https://github.com/facontidavide/Bonxai)实现的vdb继续说明：

![Bonxai数据结构](./.assets/VDB/Bonxai数据结构.png)

Bonxai和原版的openvdb实现存在差异，固定使用三层结构：

```bash
RootMap (unordered_map)  
  └─> InnerGrid (Grid<shared_ptr<LeafGrid>>)  
       └─> LeafGrid (Grid<DataT>)  
            └─> 实际数据  
```

其中RootMap层使用哈希表，InnerGrid LeafGrid 层使用 `Grid<DataT>` 类，内部是连续数组 (`DataT* data_`) 加上位掩码 (`Mask`) 。

Bonxai提供的操作接口不多，主要使用`accessor`进行数据的增加、获取和修改，本身不提供数据的删除，但可以通过`setOff`进行禁用，后续通过`releaseUnusedMemory`遍历删除对应数据，不过耗时较高。

# IVDB

## IVOX分析

IVOX为voxel-like地图，使用**稀疏结构+LRU**实现最优的效率和内存管理，这种方案应该是当前最优的地图方案。

IVOX本身在不同场景下存在一些小问题：

- voxel内部并没有进行点的管理，`capacity_`只是控制voxel的数量，voxel内部点没有进行处理，过多的点会到来效率的下降，但是如果不是长时间对着小空间范围移动，其实影响不大。
- 基于NearbyType搜索最近点， 因此其查找范围为一个`resolution_`，`GetClosestPoint`中的`max_range`其中作用不大，实际测下来NEARBY18和NEARBY26效果差别不大，强行增大`resolution_`或者增加NearbyType为124提高搜索最近点范围并不一定提高LIO精度，反而有可能导致下降，因此这个只是理论上存在问题，实际上不存在。
- 使用PHC模式时，`AddPoints`的速度会比线性模式下慢。

## 设计思路

IVDB沿用IVOX方案，一样采用**稀疏结构+LRU**，主要是将哈希表换成了VDB，leaf_grid作为最小单位（经测试，resolution不能设置太小，否则创建太多的leaf_grid会导致效率大幅度下降），同时增加了最近点查找和LRU的实现，具体优化如下：

- 增加点效率优化

  使用VDB代替了哈希表，同时对grid内的点进行有策略地限制，限制策略参考rko-lio的处理，只保留距离grid内现有点大于map_resolution的点。

  ```cpp
  if (voxel_points->size() == max_points_per_voxel_ || std::any_of(voxel_points->cbegin(), voxel_points->cend(),[&](const auto& voxel_point) { return (voxel_point - p).norm() < map_resolution; })) {
        return;
  }
  ```

- 最近点查找优化

  搜索的最大范围基于Nearby和resolution确定，减少判断，Nearby26时最大查找距离为[-resolution,resolution]，支持NEARBY18，NEARBY26，NEARBY124，其中NEARBY124首先查找NEARBY26，若满足max_num，则不再进行搜索。

  Bonxai中`posToCoord`使用`std::floor`进行近似，ivox中使用`std::round`进行近似，因此修改Bonxai统一为`std::round`，这样在一样的NEARBYTYPE下，最近点结果才能一致。

- LRU实现

  LRU处理在root_grid层级，因为在inner_grid和leaf_grid层级使用了不同的数据结构，若在leaf_grid这个层级进行滑动删除，代码设计较为复杂，同时耗时较大，因此这里的`capacity_`为root_key最大数量，一个root_grid大小为`resolution*2^(inner_bits+leaf_bits)`。

  ```cpp
    std::list<Bonxai::CoordT> lru_cache_;
    std::unordered_map<Bonxai::CoordT, std::list<Bonxai::CoordT>::iterator> lru_map_;
  ```

## GetClosestPoint改进

LIO中的点面匹配固定查找少量最近邻，一般`K`为3到5。原版实现中，`K`由`GetClosestPoint`的运行时参数传入：iVdb会把搜索范围内的全部点加入`std::vector`，iVox会在每个voxel内追加候选并执行`std::nth_element`，最后再对合并结果裁剪。该路径的候选数量随voxel数量和点密度增长，会产生堆分配、扩容和重复的候选重排。

### 固定容量Top-K

iVdb和iVox现在使用编译期容量为`K`的`std::array`保存候选。缓冲区同时记录当前最远候选的位置：

1. 缓冲区未满时直接插入，并更新最远候选索引。
2. 缓冲区已满时，距离不小于当前最远候选的点直接丢弃。
3. 更近的点替换当前最远候选，并在固定的`K`个元素中重新查找最远项。
4. 搜索结束后只排序保留的候选，结果按距离升序输出。

查询仍需计算搜索范围内各候选点的距离，但额外内存由随候选数量增长改为`O(K)`，不再创建全量候选数组。替换候选的最坏开销为`O(K)`，最终排序为`O(K log K)`；一般LIO中的`K`都较小，因此这两部分是很小的固定开销。

### 模板和接口

最近邻数量通过类模板参数指定，默认值均为5：

```cpp
using VdbMap = IVdb<pcl::PointXYZ, 5>;
using VoxMap = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT,
                                pcl::PointXYZ, 5>;

VdbMap vdb(VdbMap::Options{});
VoxMap ivox(VoxMap::Options{});
VdbMap::PointVector vdb_neighbors;
VoxMap::PointVector vox_neighbors;
vdb.GetClosestPoint(query, vdb_neighbors);
ivox.GetClosestPoint(query, vox_neighbors);
ivox.GetClosestPoint(query, vox_neighbors, max_range);
```

`GetClosestPoint`不再接受运行时`max_num`。iVox仍可通过最后一个函数参数配置`max_range`；iVdb的搜索范围由Nearby类型和voxel分辨率确定。`K=0`会触发编译期断言，修改`K`需要重新编译对应模板实例，并使每次查询的栈空间按`O(K)`增长，因此该接口适合LIO使用的小规模固定K。

## 性能测试

测试程序 `vox_comparison` 使用确定性的合成LIO场景，对比两种体素地图的插入和最近邻搜索性能。测试条件参考实际LIO配置和调用方式：

- 地图由地面、墙面和立柱表面组成，以`0.5 m`间隔采样并累计2次带噪声观测，共61354个输入点。
- iVox使用`1.0 m`分辨率，平均7.94、最大19点/voxel；iVox和iVdb均使用Nearby26和`K=5`。
- 每帧包含6000个30米范围内的表面查询点和2%外点，模拟3次IEKF迭代，共18000次查询，命中率约98%。
- 查询使用`std::execution::par_unseq`，预热2次并交替执行iVox/iVdb各10次，报告中位数、均值、范围和变异系数。

使用带调试符号的Release构建运行：

```bash
cmake -S . -B build/release -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/release -j
./build/release/vox_comparison
```

### ARM平台

测试环境：Jetson Orin NX 16GB，GCC 9.4，MAXN，`-O2 -g -DNDEBUG`，ivox和ivdb都使用线线性模式+NEARBY26模式。

一次完整进程内采样结果如下：

| 实现 | 插入耗时 | 最近邻中位数/帧 | 每次IEKF迭代 | 命中率 |
| --- | ---: | ---: | ---: | ---: |
| iVox固定Top-K | 7.413 ms | 7.322 ms | 2.441 ms | 98.0% |
| iVdb固定Top-K | 5.753 ms | 3.558 ms | 1.186 ms | 98.0% |

### GetClosestPoint优化前后对比

前后对比使用相同的地图、查询、并行模型和`-O2 -g -DNDEBUG -fno-omit-frame-pointer`编译参数。每次只替换一个数据结构的`GetClosestPoint`实现，另一个数据结构保持当前版本；优化前后交替运行5组独立进程，每个进程预热2次并在内部计时10次。下表取5个“进程内中位数”的中位数：

| 实现 | 优化前 | 固定Top-K | 加速比 | 耗时下降 | 命中率 | 平均邻居数 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| iVox | 12.266 ms/帧 | 7.405 ms/帧 | 1.66x | 39.6% | 98.0% | 4.9 |
| iVdb | 4.697 ms/帧 | 3.814 ms/帧 | 1.23x | 18.8% | 98.0% | 4.9 |

iVox优化前的5组进程中位数为`13.679, 11.959, 12.327, 12.266, 11.507 ms`，固定Top-K为`7.821, 7.359, 7.313, 7.781, 7.405 ms`，各进程内部CV范围分别为`3.190%–7.351%`和`5.260%–9.296%`。iVdb优化前为`4.714, 4.697, 4.691, 4.658, 4.889 ms`，固定Top-K为`3.597, 3.896, 3.877, 3.719, 3.814 ms`，CV范围分别为`4.973%–11.234%`和`2.939%–9.871%`。

iVox前后的checksum均为`36904.493`，iVdb前后的checksum均为`37058.260`。固定Top-K没有改变该负载下的返回数量和结果校验值，收益来自减少查询热路径中的候选容器分配和重排。iVdb原有候选集合已经受每voxel最多20点限制，因此相对收益小于iVox。

### faster-lio

测试环境：jetson-orin-nx-16g，Ubuntu 22.04，ivox使用线性模式+NEARBY18，ivdb使用线性模式+NEARBY26

数据集：outdoor_Mainbuilding_10hz_2020-12-24-16-38-00.bag

测试结果：ivdb相对于ivox，IEKF Solve and Update计算耗时下降接近一半，CPU占用有较为明显下降，数据小，内存占用区别不明显，大数据集下ivdb比ivox小一点。

- ivdb

  ```bash
  I1114 11:07:44.505065  9959 utils.h:52] >>> ===== Printing run time =====
  I1114 11:07:44.505075  9959 utils.h:54] > [     IVox Add Points ] average time usage: 0.149114 ms , called times: 1411
  I1114 11:07:44.505102  9959 utils.h:54] > [     Incremental Mapping ] average time usage: 0.435405 ms , called times: 1411
  I1114 11:07:44.505111  9959 utils.h:54] > [     ObsModel (IEKF Build Jacobian) ] average time usage: 0.0611653 ms , called times: 5641
  I1114 11:07:44.505127  9959 utils.h:54] > [     ObsModel (Lidar Match) ] average time usage: 0.607401 ms , called times: 5641
  I1114 11:07:44.505141  9959 utils.h:54] > [ Downsample PointCloud ] average time usage: 0.760394 ms , called times: 1411
  I1114 11:07:44.505149  9959 utils.h:54] > [ IEKF Solve and Update ] average time usage: 4.19231 ms , called times: 1411
  I1114 11:07:44.505158  9959 utils.h:54] > [ Preprocess (Livox) ] average time usage: 0.654761 ms , called times: 1414
  I1114 11:07:44.505167  9959 utils.h:54] > [ Undistort Pcl ] average time usage: 2.57588 ms , called times: 1412
  I1114 11:07:44.505174  9959 utils.h:59] >>> ===== Printing run time end =====
  ```

  ![ivdb_cpu_usage](./.assets/VDB/ivdb_cpu_usage.png)

  ![ivdb_memory_usage](./.assets/VDB/ivdb_memory_usage.png)

- ivox

  ```bash
  I1023 11:27:01.641669 15384 utils.h:52] >>> ===== Printing run time =====
  I1023 11:27:01.641678 15384 utils.h:54] > [     IVox Add Points ] average time usage: 0.239232 ms , called times: 1411
  I1023 11:27:01.641708 15384 utils.h:54] > [     Incremental Mapping ] average time usage: 0.587766 ms , called times: 1411
  I1023 11:27:01.641718 15384 utils.h:54] > [     ObsModel (IEKF Build Jacobian) ] average time usage: 0.0758585 ms , called times: 5641
  I1023 11:27:01.641736 15384 utils.h:54] > [     ObsModel (Lidar Match) ] average time usage: 1.45841 ms , called times: 5641
  I1023 11:27:01.641752 15384 utils.h:54] > [ Downsample PointCloud ] average time usage: 0.905352 ms , called times: 1411
  I1023 11:27:01.641762 15384 utils.h:54] > [ IEKF Solve and Update ] average time usage: 8.07555 ms , called times: 1411
  I1023 11:27:01.641772 15384 utils.h:54] > [ Preprocess (Livox) ] average time usage: 0.714139 ms , called times: 1414
  I1023 11:27:01.641779 15384 utils.h:54] > [ Undistort Pcl ] average time usage: 3.12194 ms , called times: 1412
  I1023 11:27:01.641808 15384 utils.h:59] >>> ===== Printing run time end =====
  ```

​	![ivox_cpu_usage](./.assets/VDB/ivox_cpu_usage.png)

![ivox_memory_usage](./.assets/VDB/ivox_memory_usage.png)

## 拓展

- VDB支持不同的数据结构，可以用于保存带有RGB信息的point或者图像特征点，拓展于VIO使用。
- VDB不支持多分辨率，这会导致一定的局限性。

# 参考

- 网上资料
  - [OpenVDB简介](https://cloud.tencent.com/developer/article/2197787)
  - [科研日记 | openvdb cookbook 阅读笔记](https://zhuanlan.zhihu.com/p/23099244893)
  - [Rolling-Bonxai滚动更新地图技术详解](https://www.guyuehome.com/detail?id=1969028886853349377)
  - [Optimizing Large-Scale Sparse Volumetric Data with NVIDIA NeuralVDB Early Access](https://developer.nvidia.com/blog/optimizing-large-scale-sparse-volumetric-data-with-nvidia-neuralvdb-early-access/)
  
- 开源库

  - [openvdb](https://github.com/AcademySoftwareFoundation/openvdb)
  - [Bonxai](https://github.com/facontidavide/Bonxai)
