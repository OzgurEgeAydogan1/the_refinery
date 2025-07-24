# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_wf_tron_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED wf_tron_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(wf_tron_FOUND FALSE)
  elseif(NOT wf_tron_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(wf_tron_FOUND FALSE)
  endif()
  return()
endif()
set(_wf_tron_CONFIG_INCLUDED TRUE)

# output package information
if(NOT wf_tron_FIND_QUIETLY)
  message(STATUS "Found wf_tron: 0.0.0 (${wf_tron_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'wf_tron' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT wf_tron_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(wf_tron_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${wf_tron_DIR}/${_extra}")
endforeach()
