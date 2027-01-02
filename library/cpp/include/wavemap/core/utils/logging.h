#ifndef WAVEMAP_CORE_UTILS_LOGGING_H_
#define WAVEMAP_CORE_UTILS_LOGGING_H_

#include <glog/logging.h>

// Log a message, e.g. WAVEMAP_LOG(Warning) << "Could not open " << file_path;
#define WAVEMAP_LOG(level) WAVEMAP_LOG_##level##_
#define WAVEMAP_LOG_Info_ LOG(INFO)
#define WAVEMAP_LOG_Warning_ LOG(WARNING)
#define WAVEMAP_LOG_Error_ LOG(ERROR)
#define WAVEMAP_LOG_Fatal_ LOG(FATAL)

#endif  // WAVEMAP_CORE_UTILS_LOGGING_H_
