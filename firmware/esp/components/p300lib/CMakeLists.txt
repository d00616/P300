# Portable library shared with the AVR firmware (../../../lib), host tests there
set(LIB ${CMAKE_CURRENT_LIST_DIR}/../../../lib)
idf_component_register(SRCS ${LIB}/crc.c ${LIB}/avr_image.c ${LIB}/updi.c ${LIB}/modbus_rtu.c ${LIB}/ntc.c ${LIB}/p300_gateway.c ${LIB}/p300_import.c
                            ${LIB}/p300_remote.c ${LIB}/proto.c
                       INCLUDE_DIRS ${LIB})
