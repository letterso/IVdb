#include <Eigen/Core>
#include <pcl/point_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <execution>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "ivdb/ivdb.hpp"
#include "ivox3d/ivox3d.h"

using Point = pcl::PointXYZ;
using AlignedPointVector = std::vector<Point, Eigen::aligned_allocator<Point>>;
using IVoxMap = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, Point, 5>;
using IVdbMap = IVdb<Point, 5>;

namespace {

constexpr float kMapSampleSpacing = 0.5F;
constexpr float kVoxelResolution = 1.0F;
constexpr std::size_t kMapPasses = 2;
constexpr std::size_t kScanPointCount = 6000;
constexpr std::size_t kIekfIterations = 3;
constexpr std::size_t kWarmupRuns = 2;
constexpr std::size_t kTimedRuns = 10;
constexpr std::uint32_t kRandomSeed = 42;

struct SearchWorkspace {
    explicit SearchWorkspace(std::size_t query_count)
        : nearest_points(query_count), found_counts(query_count), neighbor_counts(query_count) {}

    std::vector<AlignedPointVector> nearest_points;
    std::vector<std::size_t> found_counts;
    std::vector<std::size_t> neighbor_counts;
};

struct SearchSample {
    double elapsed_ms = 0.0;
    std::size_t found_count = 0;
    std::size_t neighbor_count = 0;
    double checksum = 0.0;
};

struct TimingStats {
    double median_ms = 0.0;
    double mean_ms = 0.0;
    double min_ms = 0.0;
    double max_ms = 0.0;
    double stddev_ms = 0.0;
    double coefficient_of_variation = 0.0;
};

Point MakePoint(float x, float y, float z) {
    Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

void AppendGround(AlignedPointVector& points) {
    constexpr int kHalfSamples = 40 / kMapSampleSpacing;
    for (int x = -kHalfSamples; x <= kHalfSamples; ++x) {
        for (int y = -kHalfSamples; y <= kHalfSamples; ++y) {
            points.push_back(MakePoint(x * kMapSampleSpacing, y * kMapSampleSpacing, 0.0F));
        }
    }
}

void AppendWalls(AlignedPointVector& points) {
    constexpr int kHalfLengthSamples = 40 / kMapSampleSpacing;
    constexpr int kWallHeightSamples = 6 / kMapSampleSpacing;
    for (int x = -kHalfLengthSamples; x <= kHalfLengthSamples; ++x) {
        for (int z = 1; z <= kWallHeightSamples; ++z) {
            points.push_back(MakePoint(x * kMapSampleSpacing, -15.0F, z * kMapSampleSpacing));
            points.push_back(MakePoint(x * kMapSampleSpacing, 15.0F, z * kMapSampleSpacing));
        }
    }

    constexpr int kFacadeHalfSamples = 15 / kMapSampleSpacing;
    for (int y = -kFacadeHalfSamples; y <= kFacadeHalfSamples; ++y) {
        for (int z = 1; z <= kWallHeightSamples; ++z) {
            points.push_back(MakePoint(25.0F, y * kMapSampleSpacing, z * kMapSampleSpacing));
        }
    }
}

void AppendColumns(AlignedPointVector& points) {
    constexpr std::array<std::array<float, 2>, 4> kCenters{{
        {{-12.0F, -8.0F}}, {{-12.0F, 8.0F}}, {{12.0F, -8.0F}}, {{12.0F, 8.0F}},
    }};
    constexpr int kAngleSamples = 4;
    constexpr int kHeightSamples = 5 / kMapSampleSpacing;
    constexpr float kRadius = 0.4F;
    constexpr float kTwoPi = 6.28318530717958647692F;

    for (const auto& center : kCenters) {
        for (int z = 1; z <= kHeightSamples; ++z) {
            for (int angle = 0; angle < kAngleSamples; ++angle) {
                const float radians = kTwoPi * static_cast<float>(angle) / kAngleSamples;
                points.push_back(MakePoint(center[0] + kRadius * std::cos(radians),
                                           center[1] + kRadius * std::sin(radians), z * kMapSampleSpacing));
            }
        }
    }
}

AlignedPointVector GenerateSurfaceSamples() {
    AlignedPointVector points;
    AppendGround(points);
    AppendWalls(points);
    AppendColumns(points);
    return points;
}

AlignedPointVector GenerateAccumulatedMap(const AlignedPointVector& surfaces) {
    std::mt19937 generator(kRandomSeed);
    std::normal_distribution<float> noise(0.0F, 0.02F);

    AlignedPointVector map_points;
    map_points.reserve(surfaces.size() * kMapPasses);
    for (std::size_t pass = 0; pass < kMapPasses; ++pass) {
        for (const Point& point : surfaces) {
            map_points.push_back(MakePoint(point.x + noise(generator), point.y + noise(generator),
                                           point.z + noise(generator)));
        }
    }
    return map_points;
}

std::array<AlignedPointVector, kIekfIterations> GenerateScanQueries(const AlignedPointVector& surfaces) {
    std::mt19937 generator(kRandomSeed + 1);
    std::normal_distribution<float> noise(0.0F, 0.015F);

    AlignedPointVector visible_surfaces;
    visible_surfaces.reserve(surfaces.size());
    for (const Point& point : surfaces) {
        if (std::hypot(point.x, point.y) <= 30.0F) {
            visible_surfaces.push_back(point);
        }
    }
    std::shuffle(visible_surfaces.begin(), visible_surfaces.end(), generator);
    visible_surfaces.resize(std::min(kScanPointCount, visible_surfaces.size()));

    constexpr std::array<std::array<float, 3>, kIekfIterations> kPoseResiduals{{
        {{0.060F, -0.040F, 0.025F}},
        {{0.025F, -0.015F, 0.010F}},
        {{0.008F, -0.005F, 0.003F}},
    }};

    std::array<AlignedPointVector, kIekfIterations> queries;
    for (std::size_t iteration = 0; iteration < kIekfIterations; ++iteration) {
        queries[iteration].reserve(visible_surfaces.size());
        for (std::size_t index = 0; index < visible_surfaces.size(); ++index) {
            const Point& point = visible_surfaces[index];
            Point query = MakePoint(point.x + kPoseResiduals[iteration][0] + noise(generator),
                                    point.y + kPoseResiduals[iteration][1] + noise(generator),
                                    point.z + kPoseResiduals[iteration][2] + noise(generator));
            if (index % 50 == 0) {
                query.z += 8.0F;
            }
            queries[iteration].push_back(query);
        }
    }
    return queries;
}

template <typename Function>
double MeasureMilliseconds(Function&& function) {
    const auto start = std::chrono::steady_clock::now();
    function();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

template <typename Map>
SearchSample RunSearch(Map& map, const std::array<AlignedPointVector, kIekfIterations>& query_sets,
                       const std::vector<std::size_t>& indices, SearchWorkspace& workspace) {
    std::fill(workspace.found_counts.begin(), workspace.found_counts.end(), 0);
    std::fill(workspace.neighbor_counts.begin(), workspace.neighbor_counts.end(), 0);

    const double elapsed_ms = MeasureMilliseconds([&] {
        for (const AlignedPointVector& queries : query_sets) {
            std::for_each(std::execution::par_unseq, indices.begin(), indices.end(), [&](std::size_t index) {
                AlignedPointVector nearest_points;
                const bool found = map.GetClosestPoint(queries[index], nearest_points);
                workspace.found_counts[index] += static_cast<std::size_t>(found);
                workspace.neighbor_counts[index] += nearest_points.size();
                workspace.nearest_points[index] = nearest_points;
            });
        }
    });

    SearchSample sample;
    sample.elapsed_ms = elapsed_ms;
    sample.found_count = std::accumulate(workspace.found_counts.begin(), workspace.found_counts.end(), std::size_t{0});
    sample.neighbor_count =
        std::accumulate(workspace.neighbor_counts.begin(), workspace.neighbor_counts.end(), std::size_t{0});
    for (const AlignedPointVector& nearest_points : workspace.nearest_points) {
        if (!nearest_points.empty()) {
            sample.checksum += nearest_points.front().x + nearest_points.back().y + nearest_points.size();
        }
    }
    return sample;
}

TimingStats SummarizeTimings(std::vector<double> timings_ms) {
    std::sort(timings_ms.begin(), timings_ms.end());

    TimingStats stats;
    const std::size_t size = timings_ms.size();
    stats.median_ms = size % 2 == 0 ? (timings_ms[size / 2 - 1] + timings_ms[size / 2]) * 0.5
                                     : timings_ms[size / 2];
    stats.mean_ms = std::accumulate(timings_ms.begin(), timings_ms.end(), 0.0) / size;
    stats.min_ms = timings_ms.front();
    stats.max_ms = timings_ms.back();

    double squared_deviation_sum = 0.0;
    for (double timing_ms : timings_ms) {
        const double deviation = timing_ms - stats.mean_ms;
        squared_deviation_sum += deviation * deviation;
    }
    stats.stddev_ms = std::sqrt(squared_deviation_sum / size);
    stats.coefficient_of_variation = stats.mean_ms == 0.0 ? 0.0 : 100.0 * stats.stddev_ms / stats.mean_ms;
    return stats;
}

void PrintSearchStats(const std::string& label, const TimingStats& stats, const SearchSample& sample,
                      std::size_t total_queries) {
    const double hit_rate = 100.0 * sample.found_count / total_queries;
    const double average_neighbors = static_cast<double>(sample.neighbor_count) / total_queries;
    const double queries_per_second = total_queries / (stats.median_ms / 1000.0);

    std::cout << label << ":\n"
              << "  median: " << stats.median_ms << " ms per scan (" << stats.median_ms / kIekfIterations
              << " ms/iteration)\n"
              << "  mean/min/max: " << stats.mean_ms << " / " << stats.min_ms << " / " << stats.max_ms
              << " ms\n"
              << "  stddev/CV: " << stats.stddev_ms << " ms / " << stats.coefficient_of_variation << "%\n"
              << "  throughput: " << queries_per_second << " queries/s\n"
              << "  hit rate: " << hit_rate << "%; average neighbors: " << average_neighbors
              << "; checksum: " << sample.checksum << '\n';
}

}  // namespace

int main() {
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "LIO-like nearest-neighbor comparison between iVox and iVdb\n";

    const AlignedPointVector surfaces = GenerateSurfaceSamples();
    const AlignedPointVector map_points = GenerateAccumulatedMap(surfaces);
    const auto query_sets = GenerateScanQueries(surfaces);
    const std::size_t scan_point_count = query_sets.front().size();
    const std::size_t total_queries = scan_point_count * kIekfIterations;

    std::cout << "Scenario:\n"
              << "  deterministic seed: " << kRandomSeed << '\n'
              << "  surface samples: " << surfaces.size() << "; accumulated map points: " << map_points.size()
              << " (" << kMapPasses << " passes)\n"
              << "  scan points: " << scan_point_count << "; IEKF iterations: " << kIekfIterations
              << "; queries per sample: " << total_queries << '\n'
              << "  map sample spacing: " << kMapSampleSpacing << " m; voxel resolution: " << kVoxelResolution
              << " m; outliers: 2%; Nearby26; K=5\n"
              << "  warmups: " << kWarmupRuns << "; timed samples: " << kTimedRuns << "\n\n";

    IVoxMap ivox({kVoxelResolution, 1.0F / kVoxelResolution, IVoxMap::NearbyType::NEARBY26, 1000000});
    IVdbMap ivdb({kVoxelResolution, 20, 100, IVdbMap::NearbyType::NEARBY26});

    const double ivox_insertion_ms = MeasureMilliseconds([&] { ivox.AddPoints(map_points); });
    const double ivdb_insertion_ms = MeasureMilliseconds([&] { ivdb.AddPoints(map_points); });
    const std::vector<float> ivox_grid_stats = ivox.StatGridPoints();
    const std::size_t ivdb_stored_points = ivdb.Pointcloud().size();

    std::cout << "Map construction:\n"
              << "  iVox: " << ivox_insertion_ms << " ms; " << ivox.NumValidGrids() << " voxels; average/max "
              << ivox_grid_stats[1] << " / " << ivox_grid_stats[2] << " points per voxel\n"
              << "  iVdb: " << ivdb_insertion_ms << " ms; " << ivdb_stored_points << " retained points\n\n";

    std::vector<std::size_t> indices(scan_point_count);
    std::iota(indices.begin(), indices.end(), 0);
    SearchWorkspace ivox_workspace(scan_point_count);
    SearchWorkspace ivdb_workspace(scan_point_count);

    for (std::size_t warmup = 0; warmup < kWarmupRuns; ++warmup) {
        RunSearch(ivox, query_sets, indices, ivox_workspace);
        RunSearch(ivdb, query_sets, indices, ivdb_workspace);
    }

    std::vector<double> ivox_timings_ms;
    std::vector<double> ivdb_timings_ms;
    ivox_timings_ms.reserve(kTimedRuns);
    ivdb_timings_ms.reserve(kTimedRuns);
    SearchSample ivox_sample;
    SearchSample ivdb_sample;
    for (std::size_t run = 0; run < kTimedRuns; ++run) {
        if (run % 2 == 0) {
            ivox_sample = RunSearch(ivox, query_sets, indices, ivox_workspace);
            ivdb_sample = RunSearch(ivdb, query_sets, indices, ivdb_workspace);
        } else {
            ivdb_sample = RunSearch(ivdb, query_sets, indices, ivdb_workspace);
            ivox_sample = RunSearch(ivox, query_sets, indices, ivox_workspace);
        }
        ivox_timings_ms.push_back(ivox_sample.elapsed_ms);
        ivdb_timings_ms.push_back(ivdb_sample.elapsed_ms);
    }

    const TimingStats ivox_stats = SummarizeTimings(ivox_timings_ms);
    const TimingStats ivdb_stats = SummarizeTimings(ivdb_timings_ms);
    std::cout << "Nearest Neighbor Search Performance:\n";
    PrintSearchStats("iVox", ivox_stats, ivox_sample, total_queries);
    PrintSearchStats("iVdb", ivdb_stats, ivdb_sample, total_queries);

    if (ivox_stats.median_ms < ivdb_stats.median_ms) {
        std::cout << "  comparison: iVox is " << ivdb_stats.median_ms / ivox_stats.median_ms << "x faster\n";
    } else {
        std::cout << "  comparison: iVdb is " << ivox_stats.median_ms / ivdb_stats.median_ms << "x faster\n";
    }

    return 0;
}
