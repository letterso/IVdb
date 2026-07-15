# IVdb

IVdb is inspired by the `sparse_voxel_grid` in [rko_lio](https://github.com/PRBonn/rko_lio) and built on [Bonxai](https://github.com/facontidavide/Bonxai). Its interface is compatible with iVox, so it can serve as a drop-in replacement in Faster-LIO and FAST-LIO2. See [faster-lio-vdb](https://github.com/letterso/faster-lio-vdb) for an integration example.

IVdb uses the `bonxai` library as its underlying voxel database. It supports dynamically adding and removing point clouds as well as nearest-neighbor queries. See the [IVdb documentation](./doc/VDB.md) for details.

## Requirements

- ubuntu 22.04
- C++17
- TBB
- Eigen
- Point Cloud Library (PCL)

## Usage

### Build

```bash
cmake -S . -B build
cmake --build build -j
```

### Static Analysis

```bash
cmake --build build --target run_cppcheck               # Run static analysis
cmake --build build --target generate_cppcheck_htm      # Generate the HTML report
cmake --build build --target all_cppcheck_reports       # Generate all reports
```

Reports are written to:

- `build/cppcheck_report.xml`
- `build/cppcheck_report.html`
