#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "ivox3d/ivox3d.h"

#include <algorithm>
#include <cstddef>
#include <vector>

namespace {

using Point = pcl::PointXYZ;
using PointVector = std::vector<Point, Eigen::aligned_allocator<Point>>;

template <std::size_t K, faster_lio::IVoxNodeType NodeType = faster_lio::IVoxNodeType::DEFAULT>
using TestIVox = faster_lio::IVox<3, NodeType, Point, K>;

Point MakePoint(float x, float y, float z) {
    Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

double DistanceSq(const Point& point, const Point& query) {
    const double dx = static_cast<double>(point.x) - query.x;
    const double dy = static_cast<double>(point.y) - query.y;
    const double dz = static_cast<double>(point.z) - query.z;
    return dx * dx + dy * dy + dz * dz;
}

template <typename VoxelMap>
typename VoxelMap::Options MakeOptions() {
    typename VoxelMap::Options options;
    options.resolution_ = 1.0F;
    options.capacity_ = 1000;
    options.nearby_type_ = VoxelMap::NearbyType::NEARBY26;
    return options;
}

template <std::size_t K>
void CheckNearestPoints(const PointVector& points, const Point& query) {
    using VoxelMap = TestIVox<K>;
    VoxelMap ivox(MakeOptions<VoxelMap>());
    ivox.AddPoints(points);

    typename VoxelMap::PointVector result;
    REQUIRE(ivox.GetClosestPoint(query, result));

    std::vector<double> expected_distances;
    expected_distances.reserve(points.size());
    for (const Point& point : points) {
        expected_distances.push_back(DistanceSq(point, query));
    }
    std::sort(expected_distances.begin(), expected_distances.end());
    expected_distances.resize(std::min(K, expected_distances.size()));

    REQUIRE(result.size() == expected_distances.size());
    for (std::size_t index = 0; index < result.size(); ++index) {
        CHECK(DistanceSq(result[index], query) == doctest::Approx(expected_distances[index]));
    }
}

TEST_CASE("empty iVox clears output and returns false") {
    using VoxelMap = TestIVox<3>;
    VoxelMap ivox(MakeOptions<VoxelMap>());
    VoxelMap::PointVector result{MakePoint(1.0F, 2.0F, 3.0F)};

    CHECK_FALSE(ivox.GetClosestPoint(MakePoint(0.0F, 0.0F, 0.0F), result));
    CHECK(result.empty());
}

TEST_CASE("class template K selects sorted nearest points across voxels") {
    const PointVector points{
        MakePoint(-1.10F, 0.02F, 0.01F), MakePoint(-0.72F, -0.04F, 0.03F),
        MakePoint(-0.25F, 0.05F, -0.02F), MakePoint(0.18F, -0.06F, 0.04F),
        MakePoint(0.43F, 0.07F, -0.05F), MakePoint(0.80F, -0.08F, 0.06F),
        MakePoint(1.20F, 0.09F, -0.07F)};

    CheckNearestPoints<3>(points, MakePoint(0.03F, 0.01F, 0.0F));
}

TEST_CASE("query returns all candidates when fewer than K exist") {
    const PointVector points{
        MakePoint(0.15F, 0.02F, 0.01F),
        MakePoint(0.38F, -0.04F, 0.03F),
        MakePoint(0.73F, 0.06F, -0.05F)};

    CheckNearestPoints<5>(points, MakePoint(0.01F, 0.0F, 0.0F));
}

TEST_CASE("max range remains configurable while neighbor count is fixed") {
    using VoxelMap = TestIVox<5>;
    VoxelMap ivox(MakeOptions<VoxelMap>());
    const VoxelMap::PointVector points{
        MakePoint(0.20F, 0.0F, 0.0F),
        MakePoint(-0.35F, 0.0F, 0.0F),
        MakePoint(0.55F, 0.0F, 0.0F)};
    ivox.AddPoints(points);

    VoxelMap::PointVector result;
    REQUIRE(ivox.GetClosestPoint(MakePoint(0.0F, 0.0F, 0.0F), result, 0.5));
    REQUIRE(result.size() == 2);
    CHECK(result[0].x == doctest::Approx(0.20F));
    CHECK(result[1].x == doctest::Approx(-0.35F));
}

TEST_CASE("fixed candidate buffer supports PHC nodes") {
    using VoxelMap = TestIVox<3, faster_lio::IVoxNodeType::PHC>;
    VoxelMap ivox(MakeOptions<VoxelMap>());
    const VoxelMap::PointVector points{
        MakePoint(0.10F, 0.02F, 0.01F), MakePoint(0.20F, -0.03F, 0.02F),
        MakePoint(0.30F, 0.04F, -0.03F), MakePoint(0.40F, -0.05F, 0.04F)};
    ivox.AddPoints(points);

    VoxelMap::PointVector result;
    REQUIRE(ivox.GetClosestPoint(MakePoint(0.0F, 0.0F, 0.0F), result));
    REQUIRE(result.size() == 3);
    CHECK(DistanceSq(result[0], Point{}) <= DistanceSq(result[1], Point{}));
    CHECK(DistanceSq(result[1], Point{}) <= DistanceSq(result[2], Point{}));
}

}  // namespace
