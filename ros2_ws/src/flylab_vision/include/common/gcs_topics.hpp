// Copyright 2026 flylab
#ifndef FLYLAB_VISION__COMMON__GCS_TOPICS_HPP_
#define FLYLAB_VISION__COMMON__GCS_TOPICS_HPP_

/// 话题契约 shim: 单一来源已迁至 flylab_control 的 gcs_topics.hpp
/// (与 flylab_gcs 的 config/topics.py 一一对应)。此头仅做命名空间注入,
/// 让 flylab_vision 内既有的 topics::XXX 用法无需改动; 新代码建议直接
/// include "gcs_topics.hpp" 并使用 flylab_control::topics::XXX。

#include <gcs_topics.hpp>  // flylab_control 安装树 (尖括号避免与本 shim 同名自包含)

namespace flylab_vision
{
namespace topics
{
using namespace flylab_control::topics;  // NOLINT
}  // namespace topics
}  // namespace flylab_vision

#endif  // FLYLAB_VISION__COMMON__GCS_TOPICS_HPP_
