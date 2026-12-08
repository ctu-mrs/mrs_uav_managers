#pragma once
#ifndef TRANSFORM_MANAGER_ERROR_TYPES_H
#define TRANSFORM_MANAGER_ERROR_TYPES_H

#include <cstdint>

namespace mrs_uav_managers
{

namespace transform_manager
{

// errorgraph error ids: the reason, the text names the input
enum class error_type_t : uint16_t
{
  nan_in_data,
  no_fix,
  transform_failed,
};

} // namespace transform_manager

} // namespace mrs_uav_managers

#endif // TRANSFORM_MANAGER_ERROR_TYPES_H
