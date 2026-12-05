"""Static milestone registry; recorded test results come from saved user runs."""

MODULE_STATUS = (
    ("core data contracts v0.1", "implemented; 52 contract tests passed; 3 synthetic examples created", "week 1"),
    ("config / CLI / CSV / readers", "W1 recorded: 86 tests passed; 2 W2 cases were skipped", "week 1"),
    ("Redwood / ETH3D / XYZ-IBD readers", "implemented; 10/10 real samples read into SpatialData", "week 1"),
    ("source previews / metadata / project structure", "verified; outputs/checks/readers/index.html", "week 1"),
    ("RGB-D backprojection / colored PLY+NPZ+JSON / axes example", "completed; 5 Redwood frames and 2 m depth-limit case verified", "week 2, step 7"),
    ("XYZ-IBD depth-to-cloud / PNG preview / Open3D viewer", "3 Photoneo frames generated and checked; outputs/xyzibd", "week 2 supplement"),
    ("automated tests (latest recorded user run)", "221 passed, 0 failures/errors/skipped; outputs/checks/tests.xml (2026-12-05)", "latest saved user run"),
    ("rigid point/cloud transforms / inverse / chains / axes demo", "completed; user demo and current full-suite results verified", "week 2, step 8"),
    ("ETH3D calibration association / local-world-camera chain audit", "completed; views 1/2 samples and current full-suite results verified", "week 2, step 9"),
    ("camera projection / deterministic z-buffer / ETH3D RGB-depth outputs", "completed; full-scan views 1/2 generated; saved arrays checked and major contours visually matched", "week 2, step 10"),
    ("hand calculations / round-trip and raster edge tests", "completed; hand demo retained; latest recorded suite 221 passed with no skips", "week 2, step 11"),
    ("voxel / SOR / radius / PCA normals", "pending implementation", "week 3"),
    ("plane / cylinder / circle / arc / least squares / distances", "pending implementation", "week 4"),
    ("point-to-point / point-to-plane / multiview ICP", "pending implementation", "week 5"),
    ("benchmark / profiling / sensitivity experiments", "pending implementation", "weeks 3-6"),
    ("FPFH + RANSAC / TSDF", "pending implementation (extension)", "week 7"),
    ("profile / ABC adapters / extra scene / handoff", "pending implementation (extension)", "week 8"),
)
