# Copyright (c) 2026 Timothy Anderson
#
# SPDX-License-Identifier: MIT

include(GNUInstallDirs)
option(INSTALL_EXAMPLES
       "Install built AgIsoStack examples and their object pools" OFF)

# Install one example alongside any pool files it reads at run time.
function(agisostack_install_example target)
  if(INSTALL_EXAMPLES)
    set(destination "${CMAKE_INSTALL_LIBEXECDIR}/agisostack-examples/${target}")
    install(TARGETS ${target} RUNTIME DESTINATION "${destination}")
    if(ARGC GREATER 1)
      install(FILES ${ARGN} DESTINATION "${destination}")
    endif()
  endif()
endfunction()
