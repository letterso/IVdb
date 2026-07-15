#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include "ivdb/ivdb.hpp"

#include <algorithm>
#include <vector>

namespace
{

using Point = pcl::PointXYZ;

Point MakePoint(float x, float y, float z)
{
    Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

double DistanceSq(const Point &point, const Point &query)
{
    const double dx = static_cast<double>(point.x) - query.x;
    const double dy = static_cast<double>(point.y) - query.y;
    const double dz = static_cast<double>(point.z) - query.z;
    return dx * dx + dy * dy + dz * dz;
}

double DistanceSq(const Eigen::Vector3d &point, const Point &query)
{
    return (point - Eigen::Vector3d(query.x, query.y, query.z)).squaredNorm();
}

template <typename Vdb>
typename Vdb::Options MakeOptions(typename Vdb::NearbyType nearby_type = Vdb::NearbyType::NEARBY26)
{
    typename Vdb::Options options;
    options.voxel_size_ = 1.0;
    options.max_points_per_voxel_ = 100;
    options.capacity_ = 1000;
    options.nearby_type_ = nearby_type;
    return options;
}

template <std::size_t K>
void ExpectMatchesStoredPoints(IVdb<Point, K> &ivdb, const Point &query)
{
    typename IVdb<Point, K>::PointVector result;
    REQUIRE(ivdb.GetClosestPoint(query, result));

    std::vector<double> expected_distances;
    for (const Eigen::Vector3d &point : ivdb.Pointcloud())
    {
        expected_distances.push_back(DistanceSq(point, query));
    }
    std::sort(expected_distances.begin(), expected_distances.end());
    expected_distances.resize(std::min(K, expected_distances.size()));

    REQUIRE(result.size() == expected_distances.size());
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        CHECK(DistanceSq(result[i], query) == doctest::Approx(expected_distances[i]).epsilon(1e-12));
    }
}

TEST_CASE("empty map clears output and returns false")
{
    using Vdb = IVdb<Point, 3>;
    Vdb ivdb(MakeOptions<Vdb>());
    Vdb::PointVector result{MakePoint(1.0F, 2.0F, 3.0F)};

    CHECK_FALSE(ivdb.GetClosestPoint(MakePoint(0.0F, 0.0F, 0.0F), result));
    CHECK(result.empty());
}

TEST_CASE("custom K selects the nearest points")
{
    using Vdb = IVdb<Point, 3>;
    Vdb ivdb(MakeOptions<Vdb>());
    const Vdb::PointVector points{
        MakePoint(-0.82F, 0.03F, 0.02F), MakePoint(-0.51F, -0.04F, 0.01F),
        MakePoint(-0.24F, 0.05F, -0.03F), MakePoint(0.18F, -0.06F, 0.04F),
        MakePoint(0.43F, 0.07F, -0.05F), MakePoint(0.69F, -0.08F, 0.06F),
        MakePoint(0.91F, 0.09F, -0.07F)};
    ivdb.AddPoints(points);

    ExpectMatchesStoredPoints(ivdb, MakePoint(0.03F, 0.01F, 0.0F));
}

TEST_CASE("query returns all candidates when fewer than K exist")
{
    using Vdb = IVdb<Point, 5>;
    Vdb ivdb(MakeOptions<Vdb>());
    const Vdb::PointVector points{
        MakePoint(0.15F, 0.02F, 0.01F), MakePoint(0.38F, -0.04F, 0.03F),
        MakePoint(0.73F, 0.06F, -0.05F)};
    ivdb.AddPoints(points);

    ExpectMatchesStoredPoints(ivdb, MakePoint(0.01F, 0.0F, 0.0F));
}

TEST_CASE("NEARBY124 expands when the first neighborhood has fewer than K points")
{
    using Vdb = IVdb<Point, 5>;
    Vdb ivdb(MakeOptions<Vdb>(Vdb::NearbyType::NEARBY124));
    const Vdb::PointVector points{
        MakePoint(0.15F, 0.02F, 0.01F), MakePoint(0.43F, -0.04F, 0.03F),
        MakePoint(2.05F, 0.03F, 0.02F), MakePoint(2.27F, -0.08F, 0.04F),
        MakePoint(2.49F, 0.11F, -0.06F), MakePoint(2.72F, -0.14F, 0.08F)};
    ivdb.AddPoints(points);

    ExpectMatchesStoredPoints(ivdb, MakePoint(0.01F, 0.0F, 0.0F));
}

} // namespace
