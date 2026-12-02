# SPDX-License-Identifier: MIT
# The scan tools' view helpers (FORK.md): a sliced cloud's answer and the
# point clouds a window selection takes: plain Qt Core and Gui.
target_sources(test_app PRIVATE tests/point_cloud_window.cpp view/PointCloudWindow.cpp view/PointCloudWindow.hpp
               view/PointClouds.cpp view/PointClouds.hpp)
