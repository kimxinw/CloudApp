# PCL links additional VTK modules at runtime. Keep them on the same Qt 6
# build as GUISupportQt, ahead of the PCL installer's VTK directory on PATH.
file(GLOB vtk_dlls "${VTK_BIN}/vtk*.dll")
if(NOT vtk_dlls OR NOT IS_DIRECTORY "${DEST}")
    message(FATAL_ERROR "Cannot deploy VTK from ${VTK_BIN} to ${DEST}")
endif()
file(COPY ${vtk_dlls} DESTINATION "${DEST}")
