/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   UpstreamMap.h
 * @brief  Read access to the map of the vendored BIEVR-LIO pipeline.
 *
 * Upstream has no accessor for its map. The explicit instantiation of a
 * template may name private members, so this reads them without any change in
 * its sources.
 */
#pragma once

#include <bievr_lio/pipeline.h>

namespace bievrlio
{
auto pipelineMap(const bievr::Pipeline & p);
auto mapVoxels(const bievr::BIEVRMap & m);

template <auto MAP>
struct PipelineAccess
{
  friend auto pipelineMap(const bievr::Pipeline & p) { return p.*MAP; }
};
template <auto VOXELS>
struct MapAccess
{
  friend auto mapVoxels(const bievr::BIEVRMap & m) { return &(m.*VOXELS); }
};

template struct PipelineAccess<&bievr::Pipeline::map_>;
template struct MapAccess<&bievr::BIEVRMap::map_>;

}  // namespace bievrlio
