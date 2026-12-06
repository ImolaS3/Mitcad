# The scan-to-CAD fork

This repository is a fork of [MitCad](https://github.com/mitcad/Mitcad)
with tools for turning 3D scans into CAD. Upstream MitCad releases often,
so our work is kept apart from MitCad's own code: it can be carried onto
each new release with as few clashes as possible.

**Based on:** MitCad v0.79.0 (`d32d956e`). Update this line after each
upstream merge.

## Where our work lives

Our code is in files of its own. MitCad's files carry only small hooks:
a registration line, a call into our code, a field, or a format added to
an existing reader. Hooks in C++ that call our code are marked
`Fork hook (FORK.md)`.

### Our own files

| File | What it is |
| --- | --- |
| `core/model/src/document/point_cloud_slices.rs` | Slice Point Cloud in the model: the slice, its command and its points |
| `core/model/src/point_cloud_files_normal_tests.rs` | Tests of reading scan normals (PLY, ASC) |
| `core/model-tests/analysis/src/point_cloud_slice_tests.rs` | Slice Point Cloud's model tests |
| `app/commands/PointCloudSlice.cpp`, `.hpp` | Slice Point Cloud's panel and drag handles |
| `app/MainWindowScanTools.cpp` | Our `MainWindow` members: slabs drawn over clouds, Insert Points handing scans on, window selection of clouds |
| `app/view/PointCloudWindow.cpp`, `.hpp` | Which clouds a window selection takes |
| `app/commands/PointCloudMove.cpp`, `.hpp` | Move Point Cloud with Free Move's arrows and rings, and its preview |
| `app/tests/point_cloud_window.cpp`, `app/tests/unit/point_cloud_window.cmake` | Unit tests of the two above |
| `core/model/src/document/point_cloud_fits.rs` | The `point_cloud_patch_fit` query: a plane or a cylinder fitted to a cloud's points about a pick, and its tests |
| `app/commands/PointCloudOrigin.cpp`, `.hpp` | Align Point Cloud to Origin: a scan squared to the origin by clicks on a flat face, a side or round face or two points, and a picked origin |

### Hooks in MitCad's files

Scan normals and `.asc` import (fork PR 1):

| File | Hook |
| --- | --- |
| `core/model/src/point_cloud_files.rs` | Reads normals in the PLY and text readers; `.asc` accepted. The largest hook: it is woven into the reader |
| `core/model/src/document/point_clouds.rs` | `normals` and `slice` fields of `PointCloud`; normals listed and returned; one call to `sliced_points_json` |
| `core/model/src/document/point_cloud_tools.rs` | Filter Point Cloud keeps the normals of the points it keeps |
| `core/model/src/exchange/serp_import.rs`, `core/import-solidcraft/src/point_clouds.rs` | `normals: None` where a cloud is built |
| `core/model/src/file/mod.rs` | File format comment |
| `core/model-tests/analysis/src/point_cloud_tests.rs` | One test appended at the end |
| `app/MainWindowPointClouds.cpp` | `.asc` in the tooltip, keywords and file filter |
| `app/files/MainWindowFiles.cpp` | Insert Points' file filter; one call to `insertScanPoints` |

Slice Point Cloud (fork PR 2):

| File | Hook |
| --- | --- |
| `core/model/src/document.rs`, `core/model/src/lib.rs` | `mod` and `pub use` of `point_cloud_slices` |
| `core/model-api/src/point_clouds.rs` | The `set_point_cloud_slice` command; `points_json` takes a slice |
| `core/model-api/src/lib.rs` | `point_cloud_points` takes `sliced` and `slice` |
| `core/model-api/src/classes.rs` | `set_point_cloud_slice` listed as a model command |
| `core/model-api/src/commands.md` | Section "Point cloud slices" at the end, and the `point_cloud_points` additions |
| `core/mcp/src/schemas/annotations.rs` | The command's MCP schema |
| `core/model-tests/analysis/src/lib.rs` | `mod point_cloud_slice_tests;` |
| `app/CMakeLists.txt` | One block at the end listing our app files |
| `app/MainWindowPointClouds.cpp` | Registers the command; marked hook lines in `followPointClouds` and `drawPointClouds` |
| `app/MainWindow.hpp` | One block declaring our members (defined in `MainWindowScanTools.cpp`) |
| `app/MainWindow.cpp` | A window selection also selects point clouds; a click or an empty selection clears them; a point cloud tool starts with the selected cloud (marked hooks in `onPicked`, `setSelection`, `startFeatureCommand`); Move and Slice Point Cloud on the view's right-click menu for selected clouds (`showContextMenu`) |
| `app/MainWindowPointClouds.cpp` (Move) | MitCad's Move Point Cloud definition handed to `pointCloudMoveCommand`; `moveDrawn` before the clouds are drawn |
| `app/browser/DocumentHost.hpp` | `previewPointCloudSlice`, `previewPointCloudMotion` |
| `app/browser/BrowserPanel.hpp`, `.cpp` | `selectPointClouds`, which selects clouds' rows (it stays in MitCad's file because it needs `BrowserTree`, defined only there) |
| `app/browser/BrowserController.cpp` | "Slice Point Cloud" on a cloud's Browser menu |
| `app/view/PointClouds.hpp`, `.cpp` | `sliced`, `highlighted` and `selected` flags of a drawn cloud, and their log words |
| `app/view/PointCloudView.cpp` | Slab points drawn larger in the preview colour; selected clouds in the selection colour |
| `app/resources/layout/default.json` | The command in the Insert menu |
| `app/COMMANDS.md` | Section "Slice Point Cloud" |

Align Point Cloud to Origin (fork PR 3):

| File | Hook |
| --- | --- |
| `core/model/src/document.rs`, `core/model/src/lib.rs` | `mod` and `pub use` of `point_cloud_fits` |
| `core/model-api/src/lib.rs` | The `point_cloud_patch_fit` query: one line in the query list, one in its dispatch (both at the end) |
| `core/model-api/src/classes.rs` | `point_cloud_patch_fit` listed as a model query |
| `core/mcp/src/query_purposes.rs` | The query's purpose |
| `core/model-api/src/commands.md` | Section "Point cloud patch fits" at the end |
| `app/MainWindowPointClouds.cpp` | Registers the command; include |
| `app/browser/BrowserController.cpp` | "Align Point Cloud to Origin" on a cloud's Browser menu |
| `app/resources/layout/default.json` | The command in the Insert menu |
| `app/COMMANDS.md` | Section "Align Point Cloud to Origin" |

Also our own `MainWindowScanTools.cpp` (right-click menu) and the
`app/CMakeLists.txt` block list it.

To see every line we changed in MitCad's files, compare with the release
we are based on: `git diff v0.79.0 -- . ':!FORK.md'`.

## Taking a new MitCad release

1. Add MitCad as a remote, once:
   `git remote add upstream https://github.com/mitcad/Mitcad.git`
2. Fetch the release: `git fetch upstream --tags`.
3. On a new branch from our current work, merge the release tag:
   `git merge vX.Y.Z`. Merging (not rebasing) keeps our history and
   needs no force-push.
4. Clashes can only be in the hook files above. For each one, keep
   MitCad's new code and put our hook back in. Our own files never clash.
5. Check that MitCad did not rename or change what our code calls (the
   build tells you): fix our files to match.
6. Run the Rust tests (`cargo test -p mitcad-model point_cloud` and
   `cargo test -p mitcad-model-tests-analysis point_cloud` in `core/`), build
   the app on the Mac, and try Insert > Point Cloud and Slice Point Cloud
   on a scan.
7. Update the "Based on" line above, then merge into the fork's main.

## Rules for new work

- Put new features in new files (`*Scan*`, `point_cloud_*`, or a module of
  their own); add to MitCad's files only the hook needed to reach them.
- Append to MitCad's shared lists (see `CLAUDE.md`, "Shared registration
  points") as one block at the end.
- Mark a C++ call into our code with `// Fork hook (FORK.md)`.
- Add each new hook to the tables above in the same change.
