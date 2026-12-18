# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Record that a target registers a plugin name in a resource index.
#
# Plugin names must be unique within a package and resource index: if another
# target of the project already registered the same name, the configuration
# fails, since a container would always load the first library.
# Registering the same name again for the same target (for example, two
# executables of one component) is fine, but it doesn't add another index
# entry.
#
# :param resource_index: the ament resource index
# :type resource_index: string
# :param plugin: the plugin name
# :type plugin: string
# :param target: the shared library target
# :type target: string
# :param caller: the name of the calling macro, for the error message
# :type caller: string
# :param is_new_var: set to TRUE if the index needs an entry for it
# :type is_new_var: string
function(_rclcpp_components_register_plugin_name resource_index plugin target caller is_new_var)
  set(_property "_RCLCPP_COMPONENTS_${resource_index}__TARGET_OF_${plugin}")
  get_property(_registered_target DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY "${_property}")
  if("${_registered_target}" STREQUAL "")
    set_property(DIRECTORY "${PROJECT_SOURCE_DIR}" PROPERTY "${_property}" "${target}")
    set(${is_new_var} TRUE PARENT_SCOPE)
  elseif("${_registered_target}" STREQUAL "${target}")
    set(${is_new_var} FALSE PARENT_SCOPE)
  else()
    message(FATAL_ERROR
      "${caller}() The plugin name '${plugin}' is already registered by the target "
      "'${_registered_target}' in the '${resource_index}' resource index, so '${target}' "
      "can't register it too. Plugin names must be unique within a package.")
  endif()
endfunction()
