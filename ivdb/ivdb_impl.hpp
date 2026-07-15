#ifndef IVDB_IMPL_HPP
#define IVDB_IMPL_HPP

#include <algorithm>
#include <array>
#include <iostream>

#include "bonxai/grid_coord.hpp"

namespace ivdb_detail
{

template <typename DistPoint, std::size_t K>
class NearestKBuffer
{
public:
    static_assert(K > 0, "NearestKBuffer capacity must be positive");

    void Insert(double distance_sq, const Eigen::Vector3d *point)
    {
        if (size_ < K)
        {
            points_[size_] = DistPoint{distance_sq, point};
            if (size_ == 0 || points_[worst_index_].dist_sq < distance_sq)
            {
                worst_index_ = size_;
            }
            ++size_;
            return;
        }

        if (distance_sq >= points_[worst_index_].dist_sq)
        {
            return;
        }

        points_[worst_index_] = DistPoint{distance_sq, point};
        worst_index_ = 0;
        for (std::size_t i = 1; i < size_; ++i)
        {
            if (points_[worst_index_].dist_sq < points_[i].dist_sq)
            {
                worst_index_ = i;
            }
        }
    }

    std::size_t Size() const { return size_; }

    template <typename PointVector>
    void CopySortedTo(PointVector &output)
    {
        std::sort(points_.begin(), points_.begin() + size_);
        output.reserve(size_);
        for (std::size_t i = 0; i < size_; ++i)
        {
            typename PointVector::value_type closest_point;
            closest_point.x = points_[i].point->x();
            closest_point.y = points_[i].point->y();
            closest_point.z = points_[i].point->z();
            output.push_back(closest_point);
        }
    }

private:
    std::array<DistPoint, K> points_;
    std::size_t size_ = 0;
    std::size_t worst_index_ = 0;
};

} // namespace ivdb_detail

template <typename PointType, std::size_t K>
IVdb<PointType, K>::IVdb(Options options)
    : options_(options),
      map_(options_.voxel_size_, options_.inner_grid_log2_dim_, options_.leaf_grid_log2_dim_)
{
    GenerateNearbyGrids();
}

template <typename PointType, std::size_t K>
void IVdb<PointType, K>::GenerateNearbyGrids()
{
    if (options_.nearby_type_ == NearbyType::NEARBY18)
    {
        nearby_grids_ = std::vector<Bonxai::CoordT>{
            Bonxai::CoordT{.x = 0, .y = 0, .z = 0}, Bonxai::CoordT{.x = -1, .y = 0, .z = 0}, Bonxai::CoordT{.x = 1, .y = 0, .z = 0}, Bonxai::CoordT{.x = 0, .y = 1, .z = 0},
            Bonxai::CoordT{.x = 0, .y = -1, .z = 0}, Bonxai::CoordT{.x = 0, .y = 0, .z = -1}, Bonxai::CoordT{.x = 0, .y = 0, .z = 1}, Bonxai::CoordT{.x = 1, .y = 1, .z = 0},
            Bonxai::CoordT{.x = -1, .y = 1, .z = 0}, Bonxai::CoordT{.x = 1, .y = -1, .z = 0}, Bonxai::CoordT{.x = -1, .y = -1, .z = 0}, Bonxai::CoordT{.x = 1, .y = 0, .z = 1},
            Bonxai::CoordT{.x = -1, .y = 0, .z = 1}, Bonxai::CoordT{.x = 1, .y = 0, .z = -1}, Bonxai::CoordT{.x = -1, .y = 0, .z = -1}, Bonxai::CoordT{.x = 0, .y = 1, .z = 1},
            Bonxai::CoordT{.x = 0, .y = -1, .z = 1}, Bonxai::CoordT{.x = 0, .y = 1, .z = -1}, Bonxai::CoordT{.x = 0, .y = -1, .z = -1}};
    }
    else if (options_.nearby_type_ == NearbyType::NEARBY26)
    {
        nearby_grids_ = std::vector<Bonxai::CoordT>{
            Bonxai::CoordT{.x = -1, .y = -1, .z = -1}, Bonxai::CoordT{.x = -1, .y = -1, .z = 0}, Bonxai::CoordT{.x = -1, .y = -1, .z = 1},
            Bonxai::CoordT{.x = -1, .y = 0, .z = -1}, Bonxai::CoordT{.x = -1, .y = 0, .z = 0}, Bonxai::CoordT{.x = -1, .y = 0, .z = 1},
            Bonxai::CoordT{.x = -1, .y = 1, .z = -1}, Bonxai::CoordT{.x = -1, .y = 1, .z = 0}, Bonxai::CoordT{.x = -1, .y = 1, .z = 1},

            Bonxai::CoordT{.x = 0, .y = -1, .z = -1}, Bonxai::CoordT{.x = 0, .y = -1, .z = 0}, Bonxai::CoordT{.x = 0, .y = -1, .z = 1},
            Bonxai::CoordT{.x = 0, .y = 0, .z = -1}, Bonxai::CoordT{.x = 0, .y = 0, .z = 0}, Bonxai::CoordT{.x = 0, .y = 0, .z = 1},
            Bonxai::CoordT{.x = 0, .y = 1, .z = -1}, Bonxai::CoordT{.x = 0, .y = 1, .z = 0}, Bonxai::CoordT{.x = 0, .y = 1, .z = 1},

            Bonxai::CoordT{.x = 1, .y = -1, .z = -1}, Bonxai::CoordT{.x = 1, .y = -1, .z = 0}, Bonxai::CoordT{.x = 1, .y = -1, .z = 1},
            Bonxai::CoordT{.x = 1, .y = 0, .z = -1}, Bonxai::CoordT{.x = 1, .y = 0, .z = 0}, Bonxai::CoordT{.x = 1, .y = 0, .z = 1},
            Bonxai::CoordT{.x = 1, .y = 1, .z = -1}, Bonxai::CoordT{.x = 1, .y = 1, .z = 0}, Bonxai::CoordT{.x = 1, .y = 1, .z = 1}};
    }
    else if (options_.nearby_type_ == NearbyType::NEARBY124)
    {
        nearby_grids_ = std::vector<Bonxai::CoordT>{
            Bonxai::CoordT{.x = -1, .y = -1, .z = -1}, Bonxai::CoordT{.x = -1, .y = -1, .z = 0}, Bonxai::CoordT{.x = -1, .y = -1, .z = 1},
            Bonxai::CoordT{.x = -1, .y = 0, .z = -1}, Bonxai::CoordT{.x = -1, .y = 0, .z = 0}, Bonxai::CoordT{.x = -1, .y = 0, .z = 1},
            Bonxai::CoordT{.x = -1, .y = 1, .z = -1}, Bonxai::CoordT{.x = -1, .y = 1, .z = 0}, Bonxai::CoordT{.x = -1, .y = 1, .z = 1},

            Bonxai::CoordT{.x = 0, .y = -1, .z = -1}, Bonxai::CoordT{.x = 0, .y = -1, .z = 0}, Bonxai::CoordT{.x = 0, .y = -1, .z = 1},
            Bonxai::CoordT{.x = 0, .y = 0, .z = -1}, Bonxai::CoordT{.x = 0, .y = 0, .z = 0}, Bonxai::CoordT{.x = 0, .y = 0, .z = 1},
            Bonxai::CoordT{.x = 0, .y = 1, .z = -1}, Bonxai::CoordT{.x = 0, .y = 1, .z = 0}, Bonxai::CoordT{.x = 0, .y = 1, .z = 1},

            Bonxai::CoordT{.x = 1, .y = -1, .z = -1}, Bonxai::CoordT{.x = 1, .y = -1, .z = 0}, Bonxai::CoordT{.x = 1, .y = -1, .z = 1},
            Bonxai::CoordT{.x = 1, .y = 0, .z = -1}, Bonxai::CoordT{.x = 1, .y = 0, .z = 0}, Bonxai::CoordT{.x = 1, .y = 0, .z = 1},
            Bonxai::CoordT{.x = 1, .y = 1, .z = -1}, Bonxai::CoordT{.x = 1, .y = 1, .z = 0}, Bonxai::CoordT{.x = 1, .y = 1, .z = 1}};

        nearby_grids_98_ = std::vector<Bonxai::CoordT>{
            Bonxai::CoordT{.x = -2, .y = -2, .z = -2}, Bonxai::CoordT{.x = -2, .y = -2, .z = -1}, Bonxai::CoordT{.x = -2, .y = -2, .z = 0}, Bonxai::CoordT{.x = -2, .y = -2, .z = 1}, Bonxai::CoordT{.x = -2, .y = -2, .z = 2},
            Bonxai::CoordT{.x = -2, .y = -1, .z = -2}, Bonxai::CoordT{.x = -2, .y = -1, .z = -1}, Bonxai::CoordT{.x = -2, .y = -1, .z = 0}, Bonxai::CoordT{.x = -2, .y = -1, .z = 1}, Bonxai::CoordT{.x = -2, .y = -1, .z = 2},
            Bonxai::CoordT{.x = -2, .y = 0, .z = -2}, Bonxai::CoordT{.x = -2, .y = 0, .z = -1}, Bonxai::CoordT{.x = -2, .y = 0, .z = 0}, Bonxai::CoordT{.x = -2, .y = 0, .z = 1}, Bonxai::CoordT{.x = -2, .y = 0, .z = 2},
            Bonxai::CoordT{.x = -2, .y = 1, .z = -2}, Bonxai::CoordT{.x = -2, .y = 1, .z = -1}, Bonxai::CoordT{.x = -2, .y = 1, .z = 0}, Bonxai::CoordT{.x = -2, .y = 1, .z = 1}, Bonxai::CoordT{.x = -2, .y = 1, .z = 2},
            Bonxai::CoordT{.x = -2, .y = 2, .z = -2}, Bonxai::CoordT{.x = -2, .y = 2, .z = -1}, Bonxai::CoordT{.x = -2, .y = 2, .z = 0}, Bonxai::CoordT{.x = -2, .y = 2, .z = 1}, Bonxai::CoordT{.x = -2, .y = 2, .z = 2},

            Bonxai::CoordT{.x = -1, .y = -2, .z = -2}, Bonxai::CoordT{.x = -1, .y = -2, .z = -1}, Bonxai::CoordT{.x = -1, .y = -2, .z = 0}, Bonxai::CoordT{.x = -1, .y = -2, .z = 1}, Bonxai::CoordT{.x = -1, .y = -2, .z = 2},
            Bonxai::CoordT{.x = -1, .y = -1, .z = -2}, Bonxai::CoordT{.x = -1, .y = -1, .z = 2},
            Bonxai::CoordT{.x = -1, .y = 0, .z = -2}, Bonxai::CoordT{.x = -1, .y = 0, .z = 2},
            Bonxai::CoordT{.x = -1, .y = 1, .z = -2}, Bonxai::CoordT{.x = -1, .y = 1, .z = 2},
            Bonxai::CoordT{.x = -1, .y = 2, .z = -2}, Bonxai::CoordT{.x = -1, .y = 2, .z = -1}, Bonxai::CoordT{.x = -1, .y = 2, .z = 0}, Bonxai::CoordT{.x = -1, .y = 2, .z = 1}, Bonxai::CoordT{.x = -1, .y = 2, .z = 2},

            Bonxai::CoordT{.x = 0, .y = -2, .z = -2}, Bonxai::CoordT{.x = 0, .y = -2, .z = -1}, Bonxai::CoordT{.x = 0, .y = -2, .z = 0}, Bonxai::CoordT{.x = 0, .y = -2, .z = 1}, Bonxai::CoordT{.x = 0, .y = -2, .z = 2},
            Bonxai::CoordT{.x = 0, .y = -1, .z = -2}, Bonxai::CoordT{.x = 0, .y = -1, .z = 2},
            Bonxai::CoordT{.x = 0, .y = 0, .z = -2}, Bonxai::CoordT{.x = 0, .y = 0, .z = 2},
            Bonxai::CoordT{.x = 0, .y = 1, .z = -2}, Bonxai::CoordT{.x = 0, .y = 1, .z = 2},
            Bonxai::CoordT{.x = 0, .y = 2, .z = -2}, Bonxai::CoordT{.x = 0, .y = 2, .z = -1}, Bonxai::CoordT{.x = 0, .y = 2, .z = 0}, Bonxai::CoordT{.x = 0, .y = 2, .z = 1}, Bonxai::CoordT{.x = 0, .y = 2, .z = 2},

            Bonxai::CoordT{.x = 1, .y = -2, .z = -2}, Bonxai::CoordT{.x = 1, .y = -2, .z = -1}, Bonxai::CoordT{.x = 1, .y = -2, .z = 0}, Bonxai::CoordT{.x = 1, .y = -2, .z = 1}, Bonxai::CoordT{.x = 1, .y = -2, .z = 2},
            Bonxai::CoordT{.x = 1, .y = -1, .z = -2}, Bonxai::CoordT{.x = 1, .y = -1, .z = 2},
            Bonxai::CoordT{.x = 1, .y = 0, .z = -2}, Bonxai::CoordT{.x = 1, .y = 0, .z = 2},
            Bonxai::CoordT{.x = 1, .y = 1, .z = -2}, Bonxai::CoordT{.x = 1, .y = 1, .z = 2},
            Bonxai::CoordT{.x = 1, .y = 2, .z = -2}, Bonxai::CoordT{.x = 1, .y = 2, .z = -1}, Bonxai::CoordT{.x = 1, .y = 2, .z = 0}, Bonxai::CoordT{.x = 1, .y = 2, .z = 1}, Bonxai::CoordT{.x = 1, .y = 2, .z = 2},

            Bonxai::CoordT{.x = 2, .y = -2, .z = -2}, Bonxai::CoordT{.x = 2, .y = -2, .z = -1}, Bonxai::CoordT{.x = 2, .y = -2, .z = 0}, Bonxai::CoordT{.x = 2, .y = -2, .z = 1}, Bonxai::CoordT{.x = 2, .y = -2, .z = 2},
            Bonxai::CoordT{.x = 2, .y = -1, .z = -2}, Bonxai::CoordT{.x = 2, .y = -1, .z = -1}, Bonxai::CoordT{.x = 2, .y = -1, .z = 0}, Bonxai::CoordT{.x = 2, .y = -1, .z = 1}, Bonxai::CoordT{.x = 2, .y = -1, .z = 2},
            Bonxai::CoordT{.x = 2, .y = 0, .z = -2}, Bonxai::CoordT{.x = 2, .y = 0, .z = -1}, Bonxai::CoordT{.x = 2, .y = 0, .z = 0}, Bonxai::CoordT{.x = 2, .y = 0, .z = 1}, Bonxai::CoordT{.x = 2, .y = 0, .z = 2},
            Bonxai::CoordT{.x = 2, .y = 1, .z = -2}, Bonxai::CoordT{.x = 2, .y = 1, .z = -1}, Bonxai::CoordT{.x = 2, .y = 1, .z = 0}, Bonxai::CoordT{.x = 2, .y = 1, .z = 1}, Bonxai::CoordT{.x = 2, .y = 1, .z = 2},
            Bonxai::CoordT{.x = 2, .y = 2, .z = -2}, Bonxai::CoordT{.x = 2, .y = 2, .z = -1}, Bonxai::CoordT{.x = 2, .y = 2, .z = 0}, Bonxai::CoordT{.x = 2, .y = 2, .z = 1}, Bonxai::CoordT{.x = 2, .y = 2, .z = 2}};
    }
    else
    {
        std::cout << "[ERROR] Unknown nearby_type!" << std::endl;
    }
}

template <typename PointType, std::size_t K>
bool IVdb<PointType, K>::GetClosestPoint(const PointType &point,
                                         PointVector &closest_points)
{
    closest_points.clear();

    const auto const_accessor = map_.createConstAccessor();
    const Eigen::Vector3d pt(point.x, point.y, point.z);
    const Bonxai::CoordT voxel = map_.posToCoord(pt);

    ivdb_detail::NearestKBuffer<DistPoint, K> candidates;
    const auto visit_voxels = [&](const auto &nearby_grids)
    {
        std::for_each(nearby_grids.cbegin(), nearby_grids.cend(), [&](const Bonxai::CoordT &voxel_shift)
                      {
            const Bonxai::CoordT query_voxel = voxel + voxel_shift;
            const VoxelBlock *voxel_points = const_accessor.value(query_voxel);
            if (voxel_points != nullptr)
            {
                for (const auto &point_in_voxel : *voxel_points)
                {
                    candidates.Insert((point_in_voxel - pt).squaredNorm(), &point_in_voxel);
                }
            } });
    };

    visit_voxels(nearby_grids_);
    if (options_.nearby_type_ == NearbyType::NEARBY124 && candidates.Size() < K)
    {
        visit_voxels(nearby_grids_98_);
    }

    if (candidates.Size() == 0)
    {
        return false;
    }

    candidates.CopySortedTo(closest_points);
    return true;
}

template <typename PointType, std::size_t K>
void IVdb<PointType, K>::AddPoints(const PointVector &points)
{
    const double map_resolution_sq = options_.voxel_size_ * options_.voxel_size_ / options_.max_points_per_voxel_;
    std::unordered_set<Bonxai::CoordT> voxel_coords;
    auto accessor = map_.createAccessor();
    std::for_each(points.cbegin(), points.cend(), [&](const PointType &point)
                  {
    Eigen::Vector3d p(point.x, point.y, point.z);
    const auto voxel_coordinate = map_.posToCoord(p);
    VoxelBlock* voxel_points = accessor.value(voxel_coordinate, /*create_if_missing=*/true);
    if (voxel_points->size() == options_.max_points_per_voxel_ ||
        std::any_of(voxel_points->cbegin(), voxel_points->cend(),
                    [&](const auto& voxel_point) { return (voxel_point - p).squaredNorm() < map_resolution_sq; })) {
      return;
    }
    voxel_points->reserve(options_.max_points_per_voxel_);
    voxel_points->emplace_back(p);
    voxel_coords.insert(map_.getRootKey(voxel_coordinate)); });

    UpdateLRU(voxel_coords);
}

template <typename PointType, std::size_t K>
void IVdb<PointType, K>::UpdateLRU(const std::unordered_set<Bonxai::CoordT> &voxel_coords)
{
    std::vector<Bonxai::CoordT> delete_voxel_coords;
    delete_voxel_coords.reserve(voxel_coords.size());
    std::for_each(voxel_coords.cbegin(), voxel_coords.cend(), [&](const Bonxai::CoordT &voxel_coord)
                  {
        auto it = lru_map_.find(voxel_coord);
        if (it != lru_map_.end()) {
            // Move to front
            lru_cache_.splice(lru_cache_.begin(), lru_cache_, it->second);
        } else {
            // Add to front
            lru_cache_.push_front(voxel_coord);
            lru_map_[voxel_coord] = lru_cache_.begin();

            // Check for eviction
            if (lru_map_.size() > options_.capacity_) {
                // Get key to evict
                const Bonxai::CoordT key_to_evict = lru_cache_.back();
                lru_cache_.pop_back();
                lru_map_.erase(key_to_evict);
                delete_voxel_coords.push_back(key_to_evict);
            }
        } });

    if (!delete_voxel_coords.empty())
    {
        std::for_each(delete_voxel_coords.cbegin(), delete_voxel_coords.cend(), [&](const Bonxai::CoordT &voxel_coord)
                      {
            auto root_it = map_.rootMap().find(voxel_coord);
            if (root_it != map_.rootMap().end()) {
                auto& inner_grid = root_it->second;
                for (auto inner_it = inner_grid.mask().beginOn(); inner_it; ++inner_it) {
                    const int32_t inner_index = *inner_it;
                    auto& leaf_grid = inner_grid.cell(inner_index);
                    if (leaf_grid->mask().isOff()) {
                        inner_grid.mask().setOff(inner_index);
                        leaf_grid.reset();
                    }
                }
                map_.rootMap().erase(voxel_coord);
            } });
    }
}

template <typename PointType, std::size_t K>
std::vector<Eigen::Vector3d> IVdb<PointType, K>::Pointcloud() const
{
    std::vector<Eigen::Vector3d> point_cloud;
    point_cloud.reserve(map_.activeCellsCount() * options_.max_points_per_voxel_);
    map_.forEachCell([&point_cloud, this](const VoxelBlock &block, const auto &)
                     { point_cloud.insert(point_cloud.end(), block.cbegin(), block.cend()); });
    return point_cloud;
}

#endif
