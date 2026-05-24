# HMM-MOS Integration with nuScenes LiDAR Dataset

## Overview

The HMM-MOS pipeline was adapted to successfully process nuScenes LiDAR data converted into KITTI-style format on a Windows environment. The core HMM-MOS motion segmentation algorithm was not modified; the work focused on filesystem compatibility, configuration handling, and runtime stability.

---

# 1. Fixed Configuration Path Handling

**File Modified:** `src/ConfigParser.hpp`

### Changes

* Added `std::filesystem` support.
* Updated:

  * `scanPath`
  * `posePath`
  * `outputFileName`
  * `outputLabelFolder`

to resolve relative paths based on the YAML configuration file location rather than the current working directory.

### Example

The following paths in `config/nuScenes_mini.yaml` now work correctly:

```yaml
scanPath: ../datasets/nuscenes_mini/scans
posePath: ../datasets/nuscenes_mini/poses.txt
outputFileName: ../results/nuscenes_mini_output.txt
```

### Purpose

Previously, the executable interpreted relative paths from the process working directory, causing dataset loading failures when launching the binary from different locations.

---

# 2. Improved Windows-Compatible Filename Sorting

**File Modified:** `src/utils.cpp`

### Changes

* Replaced the original POSIX-only path splitting logic.
* Updated `compareStrings()` to use `std::filesystem::path`.
* Added safe extraction of numeric filename stems.

### Result

Windows paths such as:

```text
datasets\nuscenes_mini\scans\000000.bin
```

are now sorted correctly during scan loading.

### Purpose

This resolved scan ordering issues and prevented runtime failures caused by incompatible path separator handling on Windows systems.

---

# 3. Added Runtime Diagnostics and Safer Filesystem Loading

**File Modified:** `src/main.cpp`

### Changes

* Added exception handling around:

  * `std::filesystem::directory_iterator`
  * file sorting operations
* Added `try/catch` blocks for safer runtime execution.

### Purpose

These changes improved debugging capability and prevented silent crashes when filesystem or dataset loading issues occurred.

---

# 4. Build and Execution Verification

### Build

The project was rebuilt successfully using CMake.

### Execution Command

```bash
.\build\Release\hmmMOS.exe .\config\nuScenes_mini.yaml
```

### Verification Results

* Successfully loaded:

  * 10 LiDAR scans
  * 10 pose entries
* Processed all scans without runtime errors.
* Program exited successfully (`exit code 0`).

---

# 5. Output Configuration

### Result File

```text
results/nuscenes_mini_output.txt
```

### Label Output Directory

```text
results/nuscenes_mini_labels/
```

---

# Final Summary

The following compatibility and stability improvements were implemented:

* Relative YAML config path resolution
* Windows-compatible scan sorting
* Safer filesystem loading and diagnostics

These modifications enabled the HMM-MOS pipeline to successfully load and process nuScenes LiDAR data converted into KITTI-style format on Windows systems without modifying the underlying motion segmentation algorithm.
