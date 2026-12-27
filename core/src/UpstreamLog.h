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
 * @file   UpstreamLog.h
 * @brief  Routes the log of the vendored BIEVR-LIO sources to the driver.
 *
 * Upstream's logger (log++) keeps one sink per translation unit, by default
 * the standard output. The build includes this header first in each upstream
 * source that writes to the log, so that they need no change.
 */
#pragma once

#include <bievr_lio/log++.h>

#include <string>

namespace bievrlio
{
void onUpstreamLog(lpp::internal::BaseSeverity severity, const std::string & text);
}

namespace
{
[[maybe_unused]] const bool upstreamLogIsRouted = []() {
  lpp::internal::logging.setLoggingFunction(&bievrlio::onUpstreamLog);
  return true;
}();
}  // namespace
